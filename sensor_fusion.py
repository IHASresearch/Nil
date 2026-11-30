"""
drone_rf_vision_fusion/sensor_fusion.py
=============================================================================
Multimodal Sensör Füzyon Motoru (RF Parmak İzi + Optik/Kamera Entegrasyonu)
- Girişler:
  * RF I/Q Verisi: (2, 1024) boyutu + SNR
  * Kamera Görüntüsü: (H, W, 3) BGR formatı
- Füzyon Yöntemleri:
  1. Adaptif Karar Düzeyi Füzyon (Adaptive Decision-Level Bayesian Fusion):
     - Ortam koşullarına (SNR ve Sis/Işık Kalitesi) göre dinamik ağırlıklandırma
     - Görsel Yanlış Alarm Bastırma (Kuş vb. hedefleri RF yokluğunda eleme)
     - Optik Körlük Telafisi (Sis/Gece durumunda RF ile erken uyarı)
     - RF Parmak İzi ile Kesin Kimliklendirme (DJI OcuSync, FPV FHSS, WiFi)
  2. Özellik Düzeyi Derin Füzyon (Feature-Level Cross-Modal Neural Fusion):
     - RF (128-boyut) + Görsel (128-boyut) = 256-boyutlu füzyon MLP ağı
- Çıktılar:
  - Birleşik Tehdit Seviyesi (Yeşil: Güvenli, Sarı: Şüpheli, Kırmızı: Dron Tehdidi)
  - Hedef Kimliği (Model/Protokol Parmak İzi)
  - Füzyon Paneli Görseli (Dashboard)
=============================================================================
"""

import os
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import torch
import torch.nn as nn
import torch.nn.functional as F

from rf_model import DroneRFFingerprintNet
from vision_module import DroneVisionDetector

CLASS_NAMES = [
    "Background_NoDrone",
    "Drone_DJI_OcuSync",
    "Drone_FPV_FHSS",
    "Drone_WiFi_Control"
]

class FeatureLevelFusionNet(nn.Module):
    """
    RF ve Görsel Gömme Vektörlerini birleştiren Derin Füzyon Ağı (Late/Feature Fusion)
    """
    def __init__(self, rf_dim=128, vis_dim=128, num_classes=4):
        super(FeatureLevelFusionNet, self).__init__()
        in_dim = rf_dim + vis_dim
        self.fc = nn.Sequential(
            nn.Linear(in_dim, 128),
            nn.BatchNorm1d(128),
            nn.ReLU(inplace=True),
            nn.Dropout(0.2),
            nn.Linear(128, 64),
            nn.ReLU(inplace=True),
            nn.Linear(64, num_classes)
        )
        
    def forward(self, rf_embed, vis_embed):
        # [Batch, 256]
        fused_vec = torch.cat([rf_embed, vis_embed], dim=1)
        logits = self.fc(fused_vec)
        return logits

class DroneSensorFusionEngine:
    """
    Tam Teşekküllü Çok Modlu Dron Tespit ve Kimliklendirme Füzyon Motoru.
    """
    def __init__(self, rf_model_path=None, device='cpu'):
        self.device = torch.device(device)
        self.classes = CLASS_NAMES
        
        # 1. RF Modelini Yükle
        self.rf_model = DroneRFFingerprintNet(num_classes=4, embedding_dim=128).to(self.device)
        if rf_model_path and os.path.exists(rf_model_path):
            self.rf_model.load_state_dict(torch.load(rf_model_path, map_location=self.device))
            print(f"[+] RF Modeli yüklendi: {rf_model_path}")
        else:
            print("[!] Uyarı: RF model ağırlıkları bulunamadı, varsayılan ağırlıklar kullanılıyor.")
        self.rf_model.eval()
        
        # 2. Görüntü Tespit Modülü
        self.vision_detector = DroneVisionDetector(embedding_dim=128)
        
        # 3. Özellik Düzeyi Derin Füzyon Modeli
        self.neural_fusion = FeatureLevelFusionNet(rf_dim=128, vis_dim=128, num_classes=4).to(self.device)
        self.neural_fusion.eval()
        
    def process_multimodal(self, iq_signal_2d, image_bgr, estimated_snr_db=10.0):
        """
        Hem RF hem de Görsel veriyi alıp birleşik füzyon kararını üretir.
        
        Parametreler:
          iq_signal_2d: (2, 1024) float32 numpy array
          image_bgr: (H, W, 3) uint8 numpy array
          estimated_snr_db: Tahmini RF SNR (dB)
          
        Dönen Değer:
          Detaylı füzyon karar sözlüğü.
        """
        # ==========================================
        # 1. RF İŞLEME VE SINIFLANDIRMA
        # ==========================================
        rf_tensor = torch.from_numpy(iq_signal_2d).unsqueeze(0).float().to(self.device)
        with torch.no_grad():
            rf_logits = self.rf_model(rf_tensor)
            rf_probs = F.softmax(rf_logits, dim=1).cpu().numpy()[0]
            rf_embed = self.rf_model.forward_features(rf_tensor)
            
        p_rf_background = float(rf_probs[0])
        p_rf_drone = float(1.0 - p_rf_background)
        rf_pred_class_idx = int(np.argmax(rf_probs))
        
        # Dron protokol/parmak izi kimliklendirmesi (Dron sınıfları: 1, 2, 3)
        drone_sub_probs = rf_probs[1:]
        rf_identified_model_idx = int(np.argmax(drone_sub_probs) + 1)
        rf_identity_name = self.classes[rf_identified_model_idx]
        rf_identity_conf = float(drone_sub_probs[rf_identified_model_idx - 1] / (np.sum(drone_sub_probs) + 1e-12))
        
        # ==========================================
        # 2. GÖRÜNTÜ İŞLEME VE OPTİK TESPİT
        # ==========================================
        vis_res = self.vision_detector.detect(image_bgr)
        p_vis_drone = vis_res["confidence"]
        q_vis = vis_res["quality"]
        vis_bbox = vis_res["bbox"]
        vis_embed = torch.from_numpy(vis_res["embedding"]).unsqueeze(0).float().to(self.device)
        
        # ==========================================
        # 3. ADAPTİF KARAR DÜZEYİ FÜZYON (BAYESIAN / EVIDENTIAL)
        # ==========================================
        # SNR'a bağlı RF güvenilirlik ağırlığı
        w_rf = 1.0 / (1.0 + np.exp(-(estimated_snr_db - 2.0) / 4.0))  # Sigmoid [0.1 .. 0.99]
        # Optik görüş kalitesine bağlı Kamera ağırlığı
        w_vis = q_vis
        
        # Ağırlıkları normalize et
        w_rf_norm = w_rf / (w_rf + w_vis + 1e-12)
        w_vis_norm = w_vis / (w_rf + w_vis + 1e-12)
        
        # Temel füzyon skoru
        p_fused_base = (w_rf_norm * p_rf_drone) + (w_vis_norm * p_vis_drone)
        
        # Sinerjik Güçlendirme (Her iki sensör de bağımsız olarak tespit ediyorsa)
        if p_rf_drone > 0.4 and p_vis_drone > 0.4:
            synergy_bonus = 0.15 * p_rf_drone * p_vis_drone
            p_fused_drone = min(0.999, p_fused_base + synergy_bonus)
        else:
            p_fused_drone = p_fused_base
            
        # ==========================================
        # 4. ÇELİŞKİ ANALİZİ VE AKILLI YORUMLAMA
        # ==========================================
        status_code = "NORMAL"
        explanation = ""
        threat_level = "GREEN"  # GREEN, YELLOW, RED
        
        # Durum 1: Görsel Yanlış Alarm Bastırma (Kamera bir şey görüyor ama RF tamamen sessiz)
        if p_vis_drone >= 0.40 and p_rf_drone < 0.20 and estimated_snr_db > -2:
            status_code = "FALSE_ALARM_SUPPRESSED"
            explanation = "Kamera havada nesne tespit etti ancak RF spektrumunda dron yayını bulunamadı. " \
                          "Hedef büyük olasılıkla kuş veya pasif uçan bir cisimdir. Yanlış alarm elendi."
            threat_level = "YELLOW"
            p_fused_drone = p_fused_drone * 0.35  # Güveni düşür
            
        # Durum 2: Optik Körlük / Erken RF Uyarısı (Kamera göremiyor ama RF çok güçlü)
        elif p_rf_drone >= 0.70 and p_vis_drone < 0.35:
            status_code = "RF_EARLY_WARNING"
            explanation = f"RF parmak izi tespiti ({rf_identity_name}) yapıldı. " \
                          f"Kamera menzil dışı, sis/gece veya engel nedeniyle görsel temas sağlayamadı. " \
                          f"Kamera yönlendirmesi (PTZ Slew-to-Cue) önerilir."
            threat_level = "RED"
            p_fused_drone = max(p_fused_drone, p_rf_drone * 0.90)
            
        # Durum 3: Doğrulanmış Çift Sensör Tehdidi (Her ikisi de net görüyor)
        elif p_rf_drone >= 0.50 and p_vis_drone >= 0.45:
            status_code = "CONFIRMED_DRONE_THREAT"
            explanation = f"RF ve Kamera sensörleri hedefi doğruladı. Dron Kimliği: {rf_identity_name}. " \
                          f"Aktif tehdit onaylandı."
            threat_level = "RED"
            
        # Durum 4: Temiz Hava Sahası
        else:
            status_code = "CLEAR_AIRSPACE"
            explanation = "Hava sahası temiz. Her iki sensörde de dron aktivitesi saptanmadı."
            threat_level = "GREEN"
            
        # ==========================================
        # 5. ÖZELLİK DÜZEYİ DERİN FÜZYON
        # ==========================================
        with torch.no_grad():
            fused_logits = self.neural_fusion(rf_embed, vis_embed)
            fused_neural_probs = F.softmax(fused_logits, dim=1).cpu().numpy()[0]
            
        return {
            "p_fused_drone": float(p_fused_drone),
            "threat_level": threat_level,
            "status_code": status_code,
            "explanation": explanation,
            "rf": {
                "p_drone": p_rf_drone,
                "all_probs": [float(p) for p in rf_probs],
                "identified_model": rf_identity_name,
                "identity_confidence": float(rf_identity_conf),
                "estimated_snr": float(estimated_snr_db),
                "weight": float(w_rf_norm)
            },
            "vision": {
                "detected": vis_res["detected"],
                "confidence": float(p_vis_drone),
                "quality": float(q_vis),
                "bbox": vis_bbox,
                "weight": float(w_vis_norm)
            },
            "neural_fusion_probs": [float(p) for p in fused_neural_probs]
        }

    def render_fusion_dashboard(self, iq_signal_2d, image_bgr, fusion_result, output_path="results/fusion_dashboard.png"):
        """
        Sensör Füzyonu Kararını ve Analizini Gösteren Kapsamlı Görsel Dashboard Üretir.
        """
        os.makedirs(os.path.dirname(output_path), exist_ok=True)
        fig = plt.figure(figsize=(16, 9), facecolor="#0e1117")
        gs = fig.add_gridspec(2, 3, hspace=0.35, wspace=0.3)
        
        # 1. Panel: Kamera Görüntüsü & Bounding Box
        ax_cam = fig.add_subplot(gs[0, 0])
        disp_img = image_bgr.copy()
        bbox = fusion_result["vision"]["bbox"]
        if bbox is not None:
            x1, y1, x2, y2 = bbox
            color = (0, 0, 255) if fusion_result["threat_level"] == "RED" else (0, 255, 255)
            cv2.rectangle(disp_img, (x1, y1), (x2, y2), color, 3)
            label = f"Hedef ({fusion_result['vision']['confidence']*100:.1f}%)"
            cv2.putText(disp_img, label, (x1, max(20, y1 - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)
            
        disp_img_rgb = cv2.cvtColor(disp_img, cv2.COLOR_BGR2RGB)
        ax_cam.imshow(disp_img_rgb)
        ax_cam.set_title(f"[KAMERA SENSÖRÜ] Görüş Kalitesi: {fusion_result['vision']['quality']*100:.1f}%", 
                         color="white", fontsize=11, fontweight="bold")
        ax_cam.axis("off")
        
        # 2. Panel: RF Spektrumu & PSD
        ax_rf = fig.add_subplot(gs[0, 1])
        I, Q = iq_signal_2d[0], iq_signal_2d[1]
        complex_iq = I + 1j * Q
        N = len(I)
        fft_vals = np.fft.fftshift(np.fft.fft(complex_iq * np.hanning(N)))
        psd_db = 20 * np.log10(np.abs(fft_vals) + 1e-12)
        freq_axis = np.linspace(-10, 10, N)
        ax_rf.plot(freq_axis, psd_db, color="#00ffcc", lw=1.5)
        ax_rf.set_facecolor("#161b22")
        ax_rf.set_title(f"[RF SENSÖRÜ] Spektrum (SNR: {fusion_result['rf']['estimated_snr']:.1f} dB)", 
                        color="white", fontsize=11, fontweight="bold")
        ax_rf.set_xlabel("Frekans Ofseti (MHz)", color="white", fontsize=9)
        ax_rf.set_ylabel("Güç (dB)", color="white", fontsize=9)
        ax_rf.tick_params(colors="white")
        ax_rf.grid(True, linestyle="--", alpha=0.3, color="#555")
        
        # 3. Panel: RF Konstelasyon Diyagramı (I vs Q)
        ax_iq = fig.add_subplot(gs[0, 2])
        ax_iq.scatter(I[:400], Q[:400], color="#ff79c6", s=10, alpha=0.7)
        ax_iq.set_facecolor("#161b22")
        ax_iq.set_title("[RF PARMAK İZİ] I/Q Konstelasyonu", color="white", fontsize=11, fontweight="bold")
        ax_iq.set_xlabel("I (In-Phase)", color="white", fontsize=9)
        ax_iq.set_ylabel("Q (Quadrature)", color="white", fontsize=9)
        ax_iq.tick_params(colors="white")
        ax_iq.grid(True, linestyle="--", alpha=0.3, color="#555")
        
        # 4. Panel: Sensör Güven & Ağırlık Karşılaştırması (Bar Chart)
        ax_bar = fig.add_subplot(gs[1, 0])
        categories = ["RF Güveni", "Kamera Güveni", "Birleşik Füzyon"]
        vals = [
            fusion_result["rf"]["p_drone"] * 100,
            fusion_result["vision"]["confidence"] * 100,
            fusion_result["p_fused_drone"] * 100
        ]
        bar_colors = ["#3498db", "#9b59b6", "#e74c3c" if fusion_result["threat_level"] == "RED" else "#2ecc71"]
        bars = ax_bar.bar(categories, vals, color=bar_colors, width=0.55)
        ax_bar.set_facecolor("#161b22")
        ax_bar.set_ylim([0, 115])
        ax_bar.set_title("[FÜZYON KARŞILAŞTIRMASI] Dron Olasılığı (%)", color="white", fontsize=11, fontweight="bold")
        ax_bar.tick_params(colors="white")
        ax_bar.grid(True, axis="y", linestyle="--", alpha=0.3, color="#555")
        for bar in bars:
            h = bar.get_height()
            ax_bar.annotate(f"{h:.1f}%", (bar.get_x() + bar.get_width() / 2, h + 2),
                            ha="center", color="white", fontweight="bold", fontsize=10)
                            
        # 5. Panel: RF Parmak İzi Dağılımı (Sınıf İhtisaslaşması)
        ax_cls = fig.add_subplot(gs[1, 1])
        short_names = ["ArkaPlan", "DJI", "FPV", "WiFi"]
        rf_dist = [p * 100 for p in fusion_result["rf"]["all_probs"]]
        ax_cls.barh(short_names, rf_dist, color="#f1c40f", height=0.5)
        ax_cls.set_facecolor("#161b22")
        ax_cls.set_xlim([0, 115])
        ax_cls.set_title("[RF İZİ] Sınıf/Model İhtimal Dağılımı (%)", color="white", fontsize=11, fontweight="bold")
        ax_cls.tick_params(colors="white")
        ax_cls.grid(True, axis="x", linestyle="--", alpha=0.3, color="#555")
        for idx, val in enumerate(rf_dist):
            ax_cls.annotate(f"{val:.1f}%", (val + 2, idx), va="center", color="white", fontweight="bold", fontsize=9)
            
        # 6. Panel: Füzyon Karar Raporu & Tehdit Seviyesi
        ax_info = fig.add_subplot(gs[1, 2])
        ax_info.set_facecolor("#161b22")
        ax_info.axis("off")
        
        t_color = "#e74c3c" if fusion_result["threat_level"] == "RED" else (
                  "#f39c12" if fusion_result["threat_level"] == "YELLOW" else "#2ecc71")
        
        info_text = (
            f"TEHDİT SEVİYESİ:  {fusion_result['threat_level']}\n"
            f"DURUM KODU:       {fusion_result['status_code']}\n"
            f"BİRLEŞİK GÜVEN:   {fusion_result['p_fused_drone']*100:.1f}%\n"
            f"─────────────────────────────────────\n"
            f"RF KİMLİĞİ:       {fusion_result['rf']['identified_model']}\n"
            f"RF KİMLİK GÜVENİ: {fusion_result['rf']['identity_confidence']*100:.1f}%\n"
            f"KAMERA AĞIRLIĞI:  {fusion_result['vision']['weight']*100:.1f}%\n"
            f"RF AĞIRLIĞI:      {fusion_result['rf']['weight']*100:.1f}%\n"
            f"─────────────────────────────────────\n"
            f"FÜZYON GEREKÇESİ:\n{fusion_result['explanation']}"
        )
        
        ax_info.text(0.05, 0.95, "FÜZYON MOTORU KARAR MATRİSİ", color=t_color,
                     fontsize=12, fontweight="bold", va="top")
        ax_info.text(0.05, 0.85, info_text, color="white", fontsize=9, va="top",
                     family="monospace", linespacing=1.4)
                     
        plt.suptitle("DRON TESPİTİ VE RF İZİYLE KİMLİKLENDİRME: MULTİMODAL SENSÖR FÜZYONU", 
                     color="white", fontsize=14, fontweight="bold", y=0.98)
        plt.subplots_adjust(top=0.91, bottom=0.08, left=0.05, right=0.96)
        plt.savefig(output_path, dpi=200, facecolor=fig.get_facecolor(), edgecolor="none")
        plt.close()
        print(f"[+] Füzyon Dashboard kaydedildi: {output_path}")

if __name__ == "__main__":
    fusion_engine = DroneSensorFusionEngine(
        rf_model_path="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/models/rf_fingerprint_best.pth"
    )
    print("Füzyon Motoru Başlatıldı.")
