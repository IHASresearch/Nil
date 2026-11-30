"""
drone_rf_vision_fusion/benchmark_fusion_comparison.py
=============================================================================
Sensör Füzyonu Öncesi ve Sonrası Kapsamlı Başarı Karşılaştırması:
1. Sadece RF Sensörü (RF-Only)
2. Sadece Kamera / Optik Sensör (Vision-Only)
3. Multimodal Sensör Füzyonu (RF + Vision Fusion)

Metrikler:
- Doğruluk (Accuracy)
- Tespit Oranı (Recall / Sensitivity)
- Yanlış Alarm Oranı (False Positive Rate - FPR)
- F1-Score
- Zorlayıcı Senaryo Başarıları (Sis, Kuş Yanlış Alarmı, Düşük SNR)
=============================================================================
"""

import os
import json
import cv2
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import torch
import torch.nn.functional as F

from rf_model import DroneRFFingerprintNet
from vision_module import DroneVisionDetector, generate_synthetic_vision_scenes
from sensor_fusion import DroneSensorFusionEngine

def run_benchmark(
    data_dir="data",
    model_path="models/rf_fingerprint_best.pth",
    results_dir="results",
    n_eval_samples=400
):
    os.makedirs(results_dir, exist_ok=True)
    device = torch.device("cpu")
    
    # 1. Verileri ve Modelleri Yükle
    X_test = np.load(os.path.join(data_dir, "X_test.npy"))
    y_test = np.load(os.path.join(data_dir, "y_test.npy"))
    snr_test = np.load(os.path.join(data_dir, "snr_test.npy"))
    y_binary = (y_test > 0).astype(int)  # 0: Dronsuz, 1: Dronlu
    
    with open(os.path.join(data_dir, "dataset_metadata.json"), "r", encoding="utf-8") as f:
        meta = json.load(f)
        
    fusion_engine = DroneSensorFusionEngine(rf_model_path=model_path, device=device)
    vision_detector = DroneVisionDetector()
    scenes = generate_synthetic_vision_scenes(os.path.join(data_dir, "vision_scenes"))
    
    # Test sahnelerini yükle
    img_clear_drone = cv2.imread(scenes["clear_drone"])
    img_fog_drone   = cv2.imread(scenes["fog_drone"])
    img_bird_fa     = cv2.imread(scenes["bird_false_alarm"])
    img_empty_sky   = cv2.imread(scenes["empty_sky"])
    
    # Çoklu ortam test kümesi oluştur (Gerçekçi koşul simülasyonu)
    # n_eval_samples kadar örnek seç
    indices = np.random.RandomState(42).choice(len(y_test), size=min(n_eval_samples, len(y_test)), replace=False)
    
    # Değerlendirme listeleri
    gt_list = []
    rf_pred_list = []
    vis_pred_list = []
    fused_pred_list = []
    
    # Koşul bazlı takip
    sub_metrics = {
        "clear_drone": {"gt": [], "rf": [], "vis": [], "fused": []},
        "fog_drone":   {"gt": [], "rf": [], "vis": [], "fused": []},
        "bird_fa":     {"gt": [], "rf": [], "vis": [], "fused": []},
        "empty_sky":   {"gt": [], "rf": [], "vis": [], "fused": []}
    }
    
    for idx in indices:
        is_drone = int(y_binary[idx])
        gt_list.append(is_drone)
        iq_sample = X_test[idx]
        snr_val = float(snr_test[idx])
        
        # Kamera görüntüsü eşleme (Zorlayıcı ortam dağılımı):
        # Eğer dron varsa: %60 normal açık hava, %40 sisli/optik engelli hava
        # Eğer dronsuz ise: %60 temiz boş gökyüzü, %40 kuş/yanlış alarm
        rand_env = np.random.RandomState(idx).rand()
        if is_drone == 1:
            if rand_env < 0.60:
                cur_img = img_clear_drone
                env_tag = "clear_drone"
            else:
                cur_img = img_fog_drone
                env_tag = "fog_drone"
        else:
            if rand_env < 0.60:
                cur_img = img_empty_sky
                env_tag = "empty_sky"
            else:
                cur_img = img_bird_fa
                env_tag = "bird_fa"
                
        # 1. Sadece RF Tahmini
        rf_t = torch.from_numpy(iq_sample).unsqueeze(0).float()
        with torch.no_grad():
            rf_out = fusion_engine.rf_model(rf_t)
            rf_probs = F.softmax(rf_out, dim=1).numpy()[0]
        p_rf_drone = float(1.0 - rf_probs[0])
        rf_pred = 1 if p_rf_drone >= 0.50 else 0
        rf_pred_list.append(rf_pred)
        
        # 2. Sadece Kamera / Optik Tahmini
        vis_res = vision_detector.detect(cur_img)
        p_vis_drone = vis_res["confidence"]
        vis_pred = 1 if p_vis_drone >= 0.40 else 0
        vis_pred_list.append(vis_pred)
        
        # 3. Multimodal Sensör Füzyonu Tahmini
        fused_res = fusion_engine.process_multimodal(iq_sample, cur_img, estimated_snr_db=snr_val)
        p_fused = fused_res["p_fused_drone"]
        # Tehdit seviyesi RED ise 1, GREEN ise 0, YELLOW ise güvene göre karar
        if fused_res["threat_level"] == "RED":
            fused_pred = 1
        elif fused_res["threat_level"] == "YELLOW":
            # Yanlış alarm bastırıldıysa 0 kabul edilir
            fused_pred = 1 if p_fused >= 0.50 else 0
        else:
            fused_pred = 0
        fused_pred_list.append(fused_pred)
        
        # Alt senaryolara kaydet
        sub_metrics[env_tag]["gt"].append(is_drone)
        sub_metrics[env_tag]["rf"].append(rf_pred)
        sub_metrics[env_tag]["vis"].append(vis_pred)
        sub_metrics[env_tag]["fused"].append(fused_pred)
        
    gt_arr = np.array(gt_list)
    rf_arr = np.array(rf_pred_list)
    vis_arr = np.array(vis_pred_list)
    fused_arr = np.array(fused_pred_list)
    
    def calc_metrics(y_true, y_pred):
        acc = np.mean(y_true == y_pred)
        tp = np.sum((y_true == 1) & (y_pred == 1))
        fp = np.sum((y_true == 0) & (y_pred == 1))
        tn = np.sum((y_true == 0) & (y_pred == 0))
        fn = np.sum((y_true == 1) & (y_pred == 0))
        
        precision = tp / (tp + fp + 1e-12)
        recall = tp / (tp + fn + 1e-12)       # Sensitivity / Dron Tespit Oranı
        specificity = tn / (tn + fp + 1e-12)  # Dronsuz ortamı doğru bilme
        fpr = fp / (fp + tn + 1e-12)          # Yanlış Alarm Oranı
        f1 = 2 * precision * recall / (precision + recall + 1e-12)
        return {
            "accuracy": float(acc),
            "precision": float(precision),
            "recall": float(recall),
            "specificity": float(specificity),
            "fpr": float(fpr),
            "f1": float(f1)
        }
        
    m_rf = calc_metrics(gt_arr, rf_arr)
    m_vis = calc_metrics(gt_arr, vis_arr)
    m_fused = calc_metrics(gt_arr, fused_arr)
    
    print("\n" + "="*85)
    print(" SENSÖR FÜZYONU ÖNCESİ VE SONRASI BAŞARI KARŞILAŞTIRMASI ")
    print("="*85)
    print(f"{'Metrik':<30} | {'Sadece RF':<15} | {'Sadece Kamera':<15} | {'FÜZYON (RF+Kamera)':<18}")
    print("-" * 85)
    print(f"{'Genel Doğruluk (Accuracy)':<30} | %{m_rf['accuracy']*100:<14.2f} | %{m_vis['accuracy']*100:<14.2f} | %{m_fused['accuracy']*100:<16.2f}")
    print(f"{'Dron Tespit Oranı (Recall)':<30} | %{m_rf['recall']*100:<14.2f} | %{m_vis['recall']*100:<14.2f} | %{m_fused['recall']*100:<16.2f}")
    print(f"{'Kesinlik (Precision)':<30} | %{m_rf['precision']*100:<14.2f} | %{m_vis['precision']*100:<14.2f} | %{m_fused['precision']*100:<16.2f}")
    print(f"{'F1-Skoru':<30} | %{m_rf['f1']*100:<14.2f} | %{m_vis['f1']*100:<14.2f} | %{m_fused['f1']*100:<16.2f}")
    print(f"{'Yanlış Alarm Oranı (FPR)':<30} | %{m_rf['fpr']*100:<14.2f} | %{m_vis['fpr']*100:<14.2f} | %{m_fused['fpr']*100:<16.2f}")
    print("="*85)
    
    # Zorlayıcı alt senaryo başarıları
    print("\n" + "-"*85)
    print(" ZORLAYICI ÇEVRESEL KOŞULLARDA BAŞARI ORANLARI (%)")
    print("-"*85)
    for tag, name in [
        ("clear_drone", "Açık Havada Dron Tespiti"),
        ("fog_drone",   "Sisli Havada Dron (Optik Körlük)"),
        ("bird_fa",     "Kuş Yanlış Alarmı Bastırma"),
        ("empty_sky",   "Temiz Boş Gökyüzü (Doğruluk)")
    ]:
        sub_gt = np.array(sub_metrics[tag]["gt"])
        sub_rf = np.array(sub_metrics[tag]["rf"])
        sub_vis = np.array(sub_metrics[tag]["vis"])
        sub_fused = np.array(sub_metrics[tag]["fused"])
        if len(sub_gt) > 0:
            acc_rf = np.mean(sub_gt == sub_rf) * 100
            acc_vis = np.mean(sub_gt == sub_vis) * 100
            acc_fused = np.mean(sub_gt == sub_fused) * 100
            print(f"{name:<35} | RF: %{acc_rf:5.1f} | Kamera: %{acc_vis:5.1f} | FÜZYON: %{acc_fused:5.1f}")
    print("="*85)
    
    # Karşılaştırma Grafiği Üret
    metrics_names = ["Genel Doğruluk", "Dron Tespit (Recall)", "F1-Skoru", "Özgüllük (Specificity)"]
    rf_vals = [m_rf["accuracy"]*100, m_rf["recall"]*100, m_rf["f1"]*100, m_rf["specificity"]*100]
    vis_vals = [m_vis["accuracy"]*100, m_vis["recall"]*100, m_vis["f1"]*100, m_vis["specificity"]*100]
    fused_vals = [m_fused["accuracy"]*100, m_fused["recall"]*100, m_fused["f1"]*100, m_fused["specificity"]*100]
    
    x = np.arange(len(metrics_names))
    width = 0.25
    
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(16, 6))
    
    # Grafik 1: Genel Metrikler
    rects1 = ax1.bar(x - width, rf_vals, width, label='Sadece RF (Füzyon Öncesi)', color='#3498db')
    rects2 = ax1.bar(x, vis_vals, width, label='Sadece Kamera (Füzyon Öncesi)', color='#e67e22')
    rects3 = ax1.bar(x + width, fused_vals, width, label='Sensör Füzyonu (RF + Kamera)', color='#2ecc71')
    
    ax1.set_ylabel('Başarım Oranı (%)', fontsize=11, fontweight='bold')
    ax1.set_title('Sensör Füzyonu Öncesi ve Sonrası Başarım Karşılaştırması', fontsize=12, fontweight='bold')
    ax1.set_xticks(x)
    ax1.set_xticklabels(metrics_names, fontsize=10)
    ax1.set_ylim([40, 108])
    ax1.grid(True, axis='y', linestyle='--', alpha=0.5)
    ax1.legend(loc='lower right', fontsize=9)
    
    for rects in [rects1, rects2, rects3]:
        for rect in rects:
            height = rect.get_height()
            ax1.annotate(f'%{height:.1f}',
                        xy=(rect.get_x() + rect.get_width() / 2, height),
                        xytext=(0, 3), textcoords="offset points",
                        ha='center', va='bottom', fontsize=8, fontweight='bold')
                        
    # Grafik 2: Yanlış Alarm Oranı (FPR - Ne kadar düşükse o kadar iyi!)
    fpr_categories = ['Sadece Kamera\n(Füzyon Öncesi)', 'Sadece RF\n(Füzyon Öncesi)', 'Sensör Füzyonu\n(RF + Kamera)']
    fpr_vals = [m_vis['fpr']*100, m_rf['fpr']*100, m_fused['fpr']*100]
    fpr_colors = ['#e74c3c', '#f39c12', '#27ae60']
    
    bars_fpr = ax2.bar(fpr_categories, fpr_vals, color=fpr_colors, width=0.5)
    ax2.set_ylabel('Yanlış Alarm Oranı (%) [Düşük Olmalı]', fontsize=11, fontweight='bold')
    ax2.set_title('Yanlış Alarm Oranı Karşılaştırması (Kuş & Gürültü Rejeksiyonu)', fontsize=12, fontweight='bold')
    ax2.set_ylim([0, max(fpr_vals) * 1.35 + 5])
    ax2.grid(True, axis='y', linestyle='--', alpha=0.5)
    
    for bar in bars_fpr:
        h = bar.get_height()
        ax2.annotate(f'%{h:.1f}',
                    xy=(bar.get_x() + bar.get_width() / 2, h),
                    xytext=(0, 3), textcoords="offset points",
                    ha='center', va='bottom', fontsize=10, fontweight='bold')
                    
    plt.tight_layout()
    chart_path = os.path.join(results_dir, "fusion_before_after_comparison.png")
    plt.savefig(chart_path, dpi=200)
    plt.close()
    print(f"[+] Karşılaştırma grafiği kaydedildi: {chart_path}")
    
    # Sonuçları JSON olarak kaydet
    out_json = {
        "rf_only": m_rf,
        "vision_only": m_vis,
        "sensor_fusion": m_fused
    }
    with open(os.path.join(results_dir, "benchmark_comparison_results.json"), "w", encoding="utf-8") as f:
        json.dump(out_json, f, indent=4)
        
    return out_json

if __name__ == "__main__":
    run_benchmark(
        data_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/data",
        model_path="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/models/rf_fingerprint_best.pth",
        results_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/results"
    )
