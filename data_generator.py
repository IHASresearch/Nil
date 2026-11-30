"""
drone_rf_vision_fusion/data_generator.py
=============================================================================
Gerçekçi Sentetik RF (I/Q) Veri Üreticisi:
- Dronlu ve Dronsuz (Arka plan gürültüsü) senaryoları.
- RF İzi (RF Fingerprinting / SEI - Specific Emitter Identification):
  * Taşıyıcı Frekans Kayması (CFO - Carrier Frequency Offset)
  * I/Q Dengesizliği (IQ Imbalance: Genlik ve Faz uyumsuzluğu)
  * Güç Yükseltici Doğrusal Olmayan Bozulmaları (PA Non-linearity - Saleh Modeli)
  * Faz Gürültüsü (Phase Noise)
- Dron İletişim Protokolleri:
  1. Background_NoDrone (Termal gürültü + Arka plan interferansı)
  2. Drone_DJI_OcuSync (OFDM tabanlı yüksek bant genişliği video/telemetri)
  3. Drone_FPV_FHSS (Frekans atlamalı GFSK kumanda sinyali)
  4. Drone_WiFi_Control (WiFi/DSSS paket patlamaları ve beacon sinyalleri)
=============================================================================
"""

import os
import json
import numpy as np

# Rastgelelik tohumu (Tekrarlanabilirlik için)
np.random.seed(42)

CLASS_NAMES = [
    "Background_NoDrone",  # 0: Dronsuz (Arka Plan Gürültüsü)
    "Drone_DJI_OcuSync",   # 1: Dronlu (DJI OcuSync - OFDM Protokolü)
    "Drone_FPV_FHSS",      # 2: Dronlu (FPV / FHSS Frekans Atlamalı)
    "Drone_WiFi_Control"   # 3: Dronlu (WiFi / DSSS Kumanda)
]

def apply_rf_hardware_impairments(iq_signal, cfo_hz, fs, amp_imb, phase_imb_deg, pa_alpha=1.0, pa_beta=0.2):
    """
    Donanımsal RF Parmak İzi (Hardware Impairments) Ekler:
    - CFO: Taşıyıcı Frekans Kayması
    - I/Q Imbalance: Kuadratür dengesizliği
    - Saleh Modeli PA Non-linearity: Güç amfisi doyumu ve faz kayması
    """
    N = len(iq_signal)
    t = np.arange(N) / fs
    
    # 1. Carrier Frequency Offset (CFO)
    cfo_rot = np.exp(1j * 2 * np.pi * cfo_hz * t)
    s = iq_signal * cfo_rot
    
    # 2. I/Q Imbalance
    I = np.real(s)
    Q = np.imag(s)
    phi = np.deg2rad(phase_imb_deg)
    I_imb = amp_imb * I
    Q_imb = Q * np.cos(phi) - I * np.sin(phi)
    s_imb = I_imb + 1j * Q_imb
    
    # 3. Power Amplifier (PA) Non-linearity (Saleh Model)
    r = np.abs(s_imb)
    theta = np.angle(s_imb)
    # AM/AM bozulması
    r_distorted = (pa_alpha * r) / (1 + pa_beta * (r ** 2) + 1e-12)
    # AM/PM bozulması
    theta_distorted = theta + (0.1 * (r ** 2)) / (1 + 0.1 * (r ** 2) + 1e-12)
    
    s_out = r_distorted * np.exp(1j * theta_distorted)
    return s_out

def add_awgn_noise(signal, snr_db):
    """Belirtilen SNR (dB) seviyesinde AWGN (Beyaz Gauss Gürültüsü) ekler."""
    sig_pwr = np.mean(np.abs(signal) ** 2)
    snr_linear = 10.0 ** (snr_db / 10.0)
    noise_pwr = sig_pwr / (snr_linear + 1e-12)
    noise = np.sqrt(noise_pwr / 2.0) * (np.random.randn(len(signal)) + 1j * np.random.randn(len(signal)))
    return signal + noise

def generate_background_iq(N, fs):
    """
    Sınıf 0: Dronsuz Ortam (Arka Plan)
    Sadece termal gürültü ve düşük güçlü dağınık çevresel sinyaller.
    """
    # Termal AWGN gürültüsü
    noise = (np.random.randn(N) + 1j * np.random.randn(N)) / np.sqrt(2)
    # Ortamdaki zayıf rastgele radyo sinyali geçişi
    t = np.arange(N) / fs
    weak_carrier = 0.15 * np.exp(1j * 2 * np.pi * np.random.uniform(-fs/3, fs/3) * t)
    s = noise + weak_carrier
    # Normalize et
    s = s / (np.std(s) + 1e-12)
    return s

def generate_dji_ocusync_iq(N, fs, snr_db):
    """
    Sınıf 1: DJI OcuSync Benzeri OFDM Sinyali
    Geniş bantlı video ve telemetri aktarımı, 64-QAM / QPSK alt taşıyıcılar.
    """
    n_subcarriers = 64
    n_ofdm_syms = int(np.ceil(N / (n_subcarriers + 16)))
    
    # QPSK / QAM sembolleri üret
    constellation = np.array([-1-1j, -1+1j, 1-1j, 1+1j]) / np.sqrt(2)
    data_syms = np.random.choice(constellation, size=(n_ofdm_syms, n_subcarriers))
    
    # Pilot ve DC sıfırlama
    data_syms[:, 0] = 0.0  # DC
    data_syms[:, [7, 21, 43, 57]] = 1.0 + 0j  # Pilot alt taşıyıcılar
    
    # IFFT ile zaman domeni sinyaline dönüştür
    time_syms = np.fft.ifft(data_syms, axis=1)
    
    # Döngüsel Önek (Cyclic Prefix - CP) ekle (16 örnek)
    cp = time_syms[:, -16:]
    ofdm_frames = np.hstack([cp, time_syms]).flatten()[:N]
    
    # Donanımsal RF izi (CFO: ~15 kHz, I/Q imbalance, PA distorsiyonu)
    cfo = np.random.normal(15000, 1500)
    amp_imb = 1.06 + np.random.normal(0, 0.01)
    phase_imb = 2.4 + np.random.normal(0, 0.2)
    
    s_rf = apply_rf_hardware_impairments(ofdm_frames, cfo, fs, amp_imb, phase_imb, pa_alpha=1.0, pa_beta=0.25)
    s_noisy = add_awgn_noise(s_rf, snr_db)
    s_noisy = s_noisy / (np.std(s_noisy) + 1e-12)
    return s_noisy

def generate_fpv_fhss_iq(N, fs, snr_db):
    """
    Sınıf 2: FPV / RC Frekans Atlamalı (FHSS) Sinyal
    Hızlı frekans sıçramaları (Frequency Hopping), dar bantlı GFSK darbeleri.
    """
    t = np.arange(N) / fs
    # 2-3 farklı frekans dilimi boyunca atlama simülasyonu
    hop_points = [0, N // 2, N]
    s_fhss = np.zeros(N, dtype=complex)
    
    for k in range(len(hop_points) - 1):
        idx_start, idx_end = hop_points[k], hop_points[k+1]
        length = idx_end - idx_start
        carrier_hop = np.random.uniform(-0.35 * fs, 0.35 * fs)
        # GFSK benzeri modülasyonlu darbe
        bits = np.random.choice([-1, 1], size=length)
        phase_accum = np.cumsum(bits * 0.15)
        pulse_shape = np.hanning(length)
        burst = pulse_shape * np.exp(1j * (2 * np.pi * carrier_hop * t[idx_start:idx_end] + phase_accum))
        s_fhss[idx_start:idx_end] = burst
        
    # Donanım izi: FPV vericileri genelde ucuz PA ve yüksek CFO taşır (~-28 kHz)
    cfo = np.random.normal(-28000, 2000)
    amp_imb = 1.12 + np.random.normal(0, 0.02)
    phase_imb = -3.8 + np.random.normal(0, 0.3)
    
    s_rf = apply_rf_hardware_impairments(s_fhss, cfo, fs, amp_imb, phase_imb, pa_alpha=0.9, pa_beta=0.45)
    s_noisy = add_awgn_noise(s_rf, snr_db)
    s_noisy = s_noisy / (np.std(s_noisy) + 1e-12)
    return s_noisy

def generate_wifi_control_iq(N, fs, snr_db):
    """
    Sınıf 3: WiFi / DSSS Tabanlı Dron Kumanda Sinyali
    Aralıklı (burst) paketler, barker kodlaması ve preamble patlamaları.
    """
    t = np.arange(N) / fs
    s_wifi = np.zeros(N, dtype=complex)
    
    # 11-chip Barker Code (802.11 DSSS)
    barker = np.array([1, -1, 1, 1, -1, 1, 1, 1, -1, -1, -1])
    # Tekrarlayarak N uzunluğuna yakın bir paket üret
    repeats = int(np.ceil(N / len(barker)))
    spread_seq = np.tile(barker, repeats)[:N]
    
    # Paket başlığı (Preamble) ve veri yükü
    packet_len = N
    carrier_freq = np.random.uniform(-0.15 * fs, 0.15 * fs)
    data_bits = np.repeat(np.random.choice([-1, 1], size=repeats), len(barker))[:N]
    dsss_signal = spread_seq * data_bits * np.exp(1j * 2 * np.pi * carrier_freq * t)
    
    # Zaman penceresi (Paket başlangıç ve bitişi)
    envelope = np.sin(np.linspace(0, np.pi, N)) ** 0.5
    s_wifi = dsss_signal * envelope
    
    # Donanımsal RF izi (Standart WiFi çipleri: CFO ~ +5 kHz, orta seviye distorsiyon)
    cfo = np.random.normal(5000, 800)
    amp_imb = 1.02 + np.random.normal(0, 0.01)
    phase_imb = 1.1 + np.random.normal(0, 0.15)
    
    s_rf = apply_rf_hardware_impairments(s_wifi, cfo, fs, amp_imb, phase_imb, pa_alpha=1.05, pa_beta=0.18)
    s_noisy = add_awgn_noise(s_rf, snr_db)
    s_noisy = s_noisy / (np.std(s_noisy) + 1e-12)
    return s_noisy

def generate_dataset(n_samples_per_class=1000, sample_length=1024, fs=20e6, snr_range=(-5, 20), output_dir="data"):
    """
    Tüm sınıflar için I/Q veri setini üretir ve diskte .npy formatında saklar.
    Format:
      - X: (Top_Sample_Sayisi, 2, sample_length) -> Kanal 0: I (In-Phase), Kanal 1: Q (Quadrature)
      - y: (Top_Sample_Sayisi,) -> [0, 1, 2, 3]
      - y_binary: (Top_Sample_Sayisi,) -> 0: Dronsuz, 1: Dronlu
    """
    os.makedirs(output_dir, exist_ok=True)
    
    X_list = []
    y_list = []
    snr_list = []
    
    print(f"[*] RF I/Q Veri Üretimi Başlatılıyor...")
    print(f"    - Sınıf Sayısı: {len(CLASS_NAMES)}")
    print(f"    - Sınıf Başına Örnek: {n_samples_per_class}")
    print(f"    - I/Q Örnek Uzunluğu: {sample_length}")
    print(f"    - Örnekleme Hızı (Fs): {fs / 1e6:.1f} MHz")
    print(f"    - SNR Aralığı: {snr_range[0]} dB ile {snr_range[1]} dB arası")
    
    for class_id, class_name in enumerate(CLASS_NAMES):
        print(f"    -> '{class_name}' üretiliyor...")
        for _ in range(n_samples_per_class):
            snr = float(np.random.uniform(snr_range[0], snr_range[1]))
            if class_id == 0:
                iq = generate_background_iq(sample_length, fs)
            elif class_id == 1:
                iq = generate_dji_ocusync_iq(sample_length, fs, snr)
            elif class_id == 2:
                iq = generate_fpv_fhss_iq(sample_length, fs, snr)
            elif class_id == 3:
                iq = generate_wifi_control_iq(sample_length, fs, snr)
            else:
                raise ValueError("Bilinmeyen sınıf")
                
            # I ve Q kanallarını 2 x N float32 tensörüne dönüştür
            I_channel = np.real(iq).astype(np.float32)
            Q_channel = np.imag(iq).astype(np.float32)
            iq_2d = np.stack([I_channel, Q_channel], axis=0)  # Shape: (2, sample_length)
            
            X_list.append(iq_2d)
            y_list.append(class_id)
            snr_list.append(snr)
            
    X = np.array(X_list, dtype=np.float32)
    y = np.array(y_list, dtype=np.int64)
    snrs = np.array(snr_list, dtype=np.float32)
    
    # Karıştır (Shuffle)
    perm = np.random.permutation(len(y))
    X = X[perm]
    y = y[perm]
    snrs = snrs[perm]
    
    # Train / Test Ayrımı (%80 Train, %20 Test)
    split_idx = int(0.8 * len(y))
    X_train, X_test = X[:split_idx], X[split_idx:]
    y_train, y_test = y[:split_idx], y[split_idx:]
    snr_train, snr_test = snrs[:split_idx], snrs[split_idx:]
    
    # Binary etiketler (0: Dronsuz, 1: Dronlu)
    y_binary_train = (y_train > 0).astype(np.int64)
    y_binary_test = (y_test > 0).astype(np.int64)
    
    # Dosyalara kaydet
    np.save(os.path.join(output_dir, "X_train.npy"), X_train)
    np.save(os.path.join(output_dir, "y_train.npy"), y_train)
    np.save(os.path.join(output_dir, "y_binary_train.npy"), y_binary_train)
    np.save(os.path.join(output_dir, "snr_train.npy"), snr_train)
    
    np.save(os.path.join(output_dir, "X_test.npy"), X_test)
    np.save(os.path.join(output_dir, "y_test.npy"), y_test)
    np.save(os.path.join(output_dir, "y_binary_test.npy"), y_binary_test)
    np.save(os.path.join(output_dir, "snr_test.npy"), snr_test)
    
    # Metadata dosyasını kaydet
    metadata = {
        "classes": CLASS_NAMES,
        "sample_length": sample_length,
        "sampling_rate_hz": fs,
        "n_total_samples": len(y),
        "n_train": len(y_train),
        "n_test": len(y_test),
        "snr_min_db": snr_range[0],
        "snr_max_db": snr_range[1],
        "shape": list(X_train.shape[1:])
    }
    
    with open(os.path.join(output_dir, "dataset_metadata.json"), "w", encoding="utf-8") as f:
        json.dump(metadata, f, indent=4, ensure_ascii=False)
        
    print(f"[+] Veri seti başarıyla oluşturuldu!")
    print(f"    - X_train boyutu: {X_train.shape}")
    print(f"    - X_test boyutu:  {X_test.shape}")
    print(f"    - Dosyalar '{output_dir}/' dizinine kaydedildi.")
    return X_train, y_train, X_test, y_test

if __name__ == "__main__":
    generate_dataset(n_samples_per_class=1000, sample_length=1024, fs=20e6, output_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/data")
