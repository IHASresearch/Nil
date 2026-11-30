# Çok Sensörlü Dron Tespit, RF Parmak İzi ile Kimliklendirme ve Optik Füzyon Sistemi

Bu proje; anti-dron (C-UAS / Counter-Unmanned Aerial Systems) sistemleri için geliştirilmiş, **Radyo Frekansı (RF) I/Q Parmak İzi Analizi**, **Optik Görüntü İşleme** ve **Çok Sensörlü Karar Füzyonu (Multimodal Sensor Fusion)** mimarisini içeren uçtan uca akademik ve endüstriyel bir çözümdür.

---

## 🎯 Projenin Amacı ve Çözülen Problemler

1. **Dronlu ve Dronsuz RF Ayrımı:** Ortam gürültüsü (termal AWGN, çevresel sinyaller) ile gerçek dron iletişim sinyallerini (OFDM, FHSS, WiFi) ayırt etmek.
2. **RF İziyle Kimliklendirme (Specific Emitter Identification - SEI):** Yalnızca dronun varlığını değil; donanımsal osilatör kayması (CFO), I/Q dengesizliği ve güç yükseltici (PA) bozulmalarını analiz ederek dronun marka/protokol tipini (DJI OcuSync, FPV/FHSS, WiFi) tespit etmek.
3. **Optik Entegrasyon:** Kamera sensörü üzerinden optik tespit, sınır kutusu (bounding box) ve görüş kalitesi ($Q_{vis}$) analizi.
4. **Sensör Füzyonu:**
   - **Kuş / Pasif Cisim Yanlış Alarm Bastırma:** Kamera havada kuş gördüğünde RF spektrumu sessiz ise yanlış alarmı %90+ oranında önlemek.
   - **Sis / Gece / Görüş Kaybında Erken Uyarı:** Kamera sisi delemese bile RF parmak izi ile dronu tespit edip PTZ kameraya yönlendirme bilgisi (Slew-to-Cue) sağlamak.

---

## 📂 Proje Dizin Yapısı

```
drone_rf_vision_fusion/
├── data/                                 # Üretilen RF I/Q ve Optik Veri Setleri
│   ├── X_train.npy                       # (3200, 2, 1024) - Eğitim I/Q Sinyalleri
│   ├── y_train.npy                       # Eğitim Etiketleri (0: ArkaPlan, 1: DJI, 2: FPV, 3: WiFi)
│   ├── y_binary_train.npy                # İkili Etiketler (0: Dronsuz, 1: Dronlu)
│   ├── snr_train.npy                     # Her örneğin SNR değeri (-5 dB ... +20 dB)
│   ├── X_test.npy                        # (800, 2, 1024) - Test I/Q Sinyalleri
│   ├── y_test.npy                        # Test Etiketleri
│   ├── snr_test.npy                      # Test SNR Değerleri
│   ├── dataset_metadata.json             # Veri seti parametreleri
│   └── vision_scenes/                    # Sentetik Optik Test Sahneleri (.jpg)
├── models/
│   └── rf_fingerprint_best.pth           # Eğitilmiş ResNet-1D RF Parmak İzi Modeli
├── results/                              # Analiz Grafikleri ve Füzyon Panelleri
│   ├── rf_iq_classes_comparison.png      # Dalga Formu, PSD ve Spektrogramlar
│   ├── rf_training_curves.png            # Loss ve Accuracy Eğrileri
│   ├── rf_confusion_matrix.png           # 4 Sınıflı Karmaşıklık Matrisi
│   ├── rf_accuracy_vs_snr.png            # SNR'a göre Başarı Grafiği
│   ├── scenario_1_dashboard.png          # Senaryo 1: Temiz Hava
│   ├── scenario_2_dashboard.png          # Senaryo 2: Net Görüşte DJI Tehdidi
│   ├── scenario_3_dashboard.png          # Senaryo 3: Sisli Havada FPV (Optik Körlük)
│   ├── scenario_4_dashboard.png          # Senaryo 4: Kuş Yanlış Alarmı Bastırma
│   ├── scenario_5_dashboard.png          # Senaryo 5: WiFi Dron Tespiti
│   └── fusion_scenarios_summary.json     # Sayısal Füzyon Test Özeti
├── data_generator.py                     # RF I/Q Sentetik Veri Üretici Motoru
├── visualize_rf.py                       # RF Sinyal ve Spektrum Görselleştirici
├── rf_model.py                           # PyTorch ResNet-1D / Complex CNN Mimarisi
├── train_rf.py                           # Model Eğitim ve Başarım Değerlendirme
├── vision_module.py                      # Kamera/Optik Tespit ve Kalite Analizörü
├── sensor_fusion.py                      # Adaptif Bayesian & Nöral Füzyon Motoru
├── run_pipeline.py                       # Uçtan Uca Test ve Senaryo Koşucusu
└── README.md                             # Proje Kılavuzu
```

---

## 🚀 Hızlı Başlangıç & Çalıştırma

### 1. Veri Üretimi
```bash
python data_generator.py
```
*4000 adet (3200 train, 800 test) gerçekçi donanım bozulmalı I/Q sinyali üretir.*

### 2. RF Sinyallerini İnceleme
```bash
python visualize_rf.py
```
*Zaman dalga formları, PSD (Güç Spektrumu) ve Spektrogram grafiğini `results/rf_iq_classes_comparison.png` olarak kaydeder.*

### 3. Model Eğitimi
```bash
python train_rf.py
```
*ResNet-1D modelini eğitir, validation accuracy, confusion matrix ve SNR benchmark grafiklerini üretir.*

### 4. Uçtan Uca Sensör Füzyon Testi
```bash
python run_pipeline.py
```
*Tüm 5 gerçek dünya senaryosunu çalıştırır, füzyon karar panellerini `results/scenario_X_dashboard.png` olarak kaydeder.*

---

## 📊 Elde Edilen Başarı Metrikleri

- **İkili Dron Tespiti (Dronlu vs Dronsuz):**
  - Genel Doğruluk: **%93.88**
  - Dron Tespit Oranı (Recall / Sensitivity): **%95.42**
  - Yanlış Alarmı Yok Sayma (Specificity): **%89.52**
- **RF Parmak İziyle Model Kimliklendirme:**
  - `Drone_FPV_FHSS`: **%99.75 F1-Score**
  - `Drone_WiFi_Control`: **%96.94 F1-Score**
  - `Drone_DJI_OcuSync`: **%88.14 F1-Score**
  - `Background_NoDrone`: **%88.47 F1-Score**
