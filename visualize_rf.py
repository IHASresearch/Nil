"""
drone_rf_vision_fusion/visualize_rf.py
=============================================================================
I/Q Verilerini Görselleştirme:
- Zaman Domeni (I ve Q dalga formları)
- Frekans Domeni (PSD - Güç Spektral Yoğunluğu)
- Spektrogram (STFT - Zaman-Frekans Şelale Grafiği)
Rapor ve sunumlarda kullanılmak üzere 'results/' klasörüne PNG olarak kaydeder.
=============================================================================
"""

import os
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

def plot_rf_samples(data_dir="data", output_dir="results"):
    os.makedirs(output_dir, exist_ok=True)
    
    with open(os.path.join(data_dir, "dataset_metadata.json"), "r", encoding="utf-8") as f:
        meta = json.load(f)
        
    X_train = np.load(os.path.join(data_dir, "X_train.npy"))
    y_train = np.load(os.path.join(data_dir, "y_train.npy"))
    classes = meta["classes"]
    fs = meta["sampling_rate_hz"]
    
    fig, axes = plt.subplots(4, 3, figsize=(16, 12))
    plt.subplots_adjust(hspace=0.45, wspace=0.3)
    
    for cls_idx, cls_name in enumerate(classes):
        # Bu sınıfa ait ilk örneği bul
        sample_idx = np.where(y_train == cls_idx)[0][0]
        iq_sample = X_train[sample_idx]  # Shape: (2, 1024)
        I = iq_sample[0]
        Q = iq_sample[1]
        complex_iq = I + 1j * Q
        N = len(I)
        t_us = np.arange(N) / (fs / 1e6)  # Mikrosaniye
        
        # 1. Sütun: Zaman Domeni (I ve Q)
        ax_time = axes[cls_idx, 0]
        ax_time.plot(t_us[:200], I[:200], label='I (In-Phase)', color='#1f77b4', alpha=0.85)
        ax_time.plot(t_us[:200], Q[:200], label='Q (Quadrature)', color='#ff7f0e', alpha=0.85)
        ax_time.set_title(f"[{cls_name}] Zaman Domeni (İlk 200 Örnek)", fontsize=10, fontweight='bold')
        ax_time.set_xlabel("Zaman (µs)", fontsize=8)
        ax_time.set_ylabel("Genlik", fontsize=8)
        ax_time.grid(True, linestyle='--', alpha=0.5)
        if cls_idx == 0:
            ax_time.legend(loc='upper right', fontsize=8)
            
        # 2. Sütun: Güç Spektral Yoğunluğu (PSD)
        ax_psd = axes[cls_idx, 1]
        fft_vals = np.fft.fftshift(np.fft.fft(complex_iq * np.hanning(N)))
        psd_db = 20 * np.log10(np.abs(fft_vals) + 1e-12)
        freq_mhz = np.fft.fftshift(np.fft.fftfreq(N, d=1/fs)) / 1e6
        ax_psd.plot(freq_mhz, psd_db, color='#2ca02c')
        ax_psd.set_title(f"[{cls_name}] Frekans Spektrumu (PSD)", fontsize=10, fontweight='bold')
        ax_psd.set_xlabel("Frekans (MHz)", fontsize=8)
        ax_psd.set_ylabel("Güç (dB)", fontsize=8)
        ax_psd.grid(True, linestyle='--', alpha=0.5)
        
        # 3. Sütun: Spektrogram (STFT)
        ax_spec = axes[cls_idx, 2]
        Pxx, freqs, bins, im = ax_spec.specgram(complex_iq, NFFT=128, Fs=fs/1e6, noverlap=64, cmap='viridis')
        ax_spec.set_title(f"[{cls_name}] Spektrogram (STFT)", fontsize=10, fontweight='bold')
        ax_spec.set_xlabel("Zaman (µs)", fontsize=8)
        ax_spec.set_ylabel("Frekans (MHz)", fontsize=8)
        
    out_file = os.path.join(output_dir, "rf_iq_classes_comparison.png")
    plt.suptitle("Sentetik Dron RF I/Q Sinyalleri & Parmak İzi Spektrum Analizi", fontsize=14, fontweight='bold', y=0.99)
    plt.tight_layout()
    plt.savefig(out_file, dpi=200, bbox_inches='tight')
    plt.close()
    print(f"[+] RF Görselleştirme kaydedildi: {out_file}")

if __name__ == "__main__":
    plot_rf_samples(
        data_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/data",
        output_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/results"
    )
