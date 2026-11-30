"""
drone_rf_vision_fusion/train_rf.py
=============================================================================
RF Parmak İzi ve Dron Tespit Model Eğitimi (PyTorch)
- Model: ResNet1D_RF
- Optimizasyon: AdamW, Cosine Annealing LR
- Değerlendirme:
  * Çok sınıflı doğruluk (Multi-class Accuracy & F1-Score)
  * İkili dron tespiti (Dronlu vs Dronsuz Karmaşıklık Matrisi)
  * SNR seviyesine göre doğruluk eğrisi (Accuracy vs. SNR Benchmark)
- Çıktılar:
  * 'models/rf_fingerprint_best.pth' (Ağırlıklar)
  * 'results/rf_training_curves.png'
  * 'results/rf_confusion_matrix.png'
  * 'results/rf_accuracy_vs_snr.png'
=============================================================================
"""

import os
import json
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

import torch
import torch.nn as nn
from torch.utils.data import TensorDataset, DataLoader

from rf_model import DroneRFFingerprintNet

def train_rf_model(
    data_dir="data",
    model_dir="models",
    results_dir="results",
    epochs=25,
    batch_size=64,
    learning_rate=1e-3,
    device=None
):
    if device is None:
        device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[*] Cihaz: {device}")
    
    os.makedirs(model_dir, exist_ok=True)
    os.makedirs(results_dir, exist_ok=True)
    
    # 1. Veriyi Yükle
    print("[*] Veri seti yükleniyor...")
    X_train = np.load(os.path.join(data_dir, "X_train.npy"))
    y_train = np.load(os.path.join(data_dir, "y_train.npy"))
    X_test  = np.load(os.path.join(data_dir, "X_test.npy"))
    y_test  = np.load(os.path.join(data_dir, "y_test.npy"))
    snr_test = np.load(os.path.join(data_dir, "snr_test.npy"))
    
    with open(os.path.join(data_dir, "dataset_metadata.json"), "r", encoding="utf-8") as f:
        meta = json.load(f)
    classes = meta["classes"]
    
    # Tensorlara dönüştür
    t_X_train = torch.from_numpy(X_train).float()
    t_y_train = torch.from_numpy(y_train).long()
    t_X_test  = torch.from_numpy(X_test).float()
    t_y_test  = torch.from_numpy(y_test).long()
    
    train_dataset = TensorDataset(t_X_train, t_y_train)
    test_dataset  = TensorDataset(t_X_test, t_y_test)
    
    train_loader = DataLoader(train_dataset, batch_size=batch_size, shuffle=True, drop_last=True)
    test_loader  = DataLoader(test_dataset, batch_size=batch_size, shuffle=False)
    
    # 2. Modeli Başlat
    model = DroneRFFingerprintNet(in_channels=2, num_classes=len(classes), embedding_dim=128).to(device)
    criterion = nn.CrossEntropyLoss()
    optimizer = torch.optim.AdamW(model.parameters(), lr=learning_rate, weight_decay=1e-4)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=epochs)
    
    history = {
        "train_loss": [],
        "train_acc": [],
        "val_loss": [],
        "val_acc": []
    }
    
    best_val_acc = 0.0
    best_model_path = os.path.join(model_dir, "rf_fingerprint_best.pth")
    
    print("\n" + "="*60)
    print(" RF DERİN ÖĞRENME MODEL EĞİTİMİ BAŞLADI ")
    print("="*60)
    
    for epoch in range(1, epochs + 1):
        model.train()
        running_loss = 0.0
        correct_train = 0
        total_train = 0
        
        for batch_x, batch_y in train_loader:
            batch_x, batch_y = batch_x.to(device), batch_y.to(device)
            optimizer.zero_grad()
            
            outputs = model(batch_x)
            loss = criterion(outputs, batch_y)
            loss.backward()
            optimizer.step()
            
            running_loss += loss.item() * batch_x.size(0)
            preds = torch.argmax(outputs, dim=1)
            correct_train += (preds == batch_y).sum().item()
            total_train += batch_x.size(0)
            
        scheduler.step()
        
        epoch_train_loss = running_loss / total_train
        epoch_train_acc = correct_train / total_train
        
        # Doğrulama (Validation)
        model.eval()
        val_loss = 0.0
        correct_val = 0
        total_val = 0
        
        with torch.no_grad():
            for batch_x, batch_y in test_loader:
                batch_x, batch_y = batch_x.to(device), batch_y.to(device)
                outputs = model(batch_x)
                loss = criterion(outputs, batch_y)
                val_loss += loss.item() * batch_x.size(0)
                preds = torch.argmax(outputs, dim=1)
                correct_val += (preds == batch_y).sum().item()
                total_val += batch_x.size(0)
                
        epoch_val_loss = val_loss / total_val
        epoch_val_acc = correct_val / total_val
        
        history["train_loss"].append(epoch_train_loss)
        history["train_acc"].append(epoch_train_acc)
        history["val_loss"].append(epoch_val_loss)
        history["val_acc"].append(epoch_val_acc)
        
        print(f"Epoch [{epoch:02d}/{epochs:02d}] "
              f"| Train Loss: {epoch_train_loss:.4f} Acc: {epoch_train_acc*100:.2f}% "
              f"| Val Loss: {epoch_val_loss:.4f} Acc: {epoch_val_acc*100:.2f}%")
        
        if epoch_val_acc > best_val_acc:
            best_val_acc = epoch_val_acc
            torch.save(model.state_dict(), best_model_path)
            
    print(f"\n[+] Eğitim tamamlandı! En yüksek doğrulama başarısı: {best_val_acc*100:.2f}%")
    print(f"[+] En iyi model ağırlıkları kaydedildi: {best_model_path}")
    
    # 3. Test Değerlendirmesi & Karmaşıklık Matrisi (Confusion Matrix)
    model.load_state_dict(torch.load(best_model_path))
    model.eval()
    
    all_preds = []
    all_targets = []
    with torch.no_grad():
        for batch_x, batch_y in test_loader:
            batch_x = batch_x.to(device)
            outputs = model(batch_x)
            preds = torch.argmax(outputs, dim=1).cpu().numpy()
            all_preds.extend(preds)
            all_targets.extend(batch_y.numpy())
            
    all_preds = np.array(all_preds)
    all_targets = np.array(all_targets)
    
    # 4 Sınıflı Karmaşıklık Matrisi Hesapla
    num_cls = len(classes)
    cm = np.zeros((num_cls, num_cls), dtype=int)
    for t, p in zip(all_targets, all_preds):
        cm[t, p] += 1
        
    print("\n" + "="*50)
    print("DETAYLI RF PARMAK İZİ BAŞARI RAPORU")
    print("="*50)
    for i, cname in enumerate(classes):
        precision = cm[i, i] / (np.sum(cm[:, i]) + 1e-12)
        recall = cm[i, i] / (np.sum(cm[i, :]) + 1e-12)
        f1 = 2 * precision * recall / (precision + recall + 1e-12)
        print(f"[{cname}]:")
        print(f"   Precision: {precision*100:6.2f}% | Recall: {recall*100:6.2f}% | F1: {f1*100:6.2f}%")
        
    # İkili (Binary) Değerlendirme (Dronsuz vs Dronlu)
    bin_targets = (all_targets > 0).astype(int)
    bin_preds = (all_preds > 0).astype(int)
    bin_acc = np.mean(bin_targets == bin_preds)
    # True Positives, False Positives, True Negatives, False Negatives
    tp = np.sum((bin_targets == 1) & (bin_preds == 1))
    fp = np.sum((bin_targets == 0) & (bin_preds == 1))
    tn = np.sum((bin_targets == 0) & (bin_preds == 0))
    fn = np.sum((bin_targets == 1) & (bin_preds == 0))
    sensitivity = tp / (tp + fn + 1e-12)
    specificity = tn / (tn + fp + 1e-12)
    
    print("-" * 50)
    print(f"İkili Dron Tespiti (Dronlu vs Dronsuz):")
    print(f"   Genel Doğruluk:     {bin_acc*100:.2f}%")
    print(f"   Dron Tespit Oranı (Sensitivity/Recall): {sensitivity*100:.2f}%")
    print(f"   Yanlış Alarm Yok Sayma (Specificity):   {specificity*100:.2f}%")
    print("="*50)
    
    # 4. Grafikleri Çiz ve Kaydet
    # Grafik 1: Öğrenme Eğrileri (Loss ve Accuracy)
    plt.figure(figsize=(12, 5))
    plt.subplot(1, 2, 1)
    plt.plot(range(1, epochs + 1), history["train_loss"], label="Eğitim Kaybı", color="#1f77b4", lw=2)
    plt.plot(range(1, epochs + 1), history["val_loss"], label="Doğrulama Kaybı", color="#d62728", lw=2)
    plt.title("Eğitim ve Doğrulama Kaybı (Cross-Entropy Loss)")
    plt.xlabel("Epoch")
    plt.ylabel("Loss")
    plt.legend()
    plt.grid(True, linestyle="--", alpha=0.6)
    
    plt.subplot(1, 2, 2)
    plt.plot(range(1, epochs + 1), [a*100 for a in history["train_acc"]], label="Eğitim Doğruluğu", color="#1f77b4", lw=2)
    plt.plot(range(1, epochs + 1), [a*100 for a in history["val_acc"]], label="Doğrulama Doğruluğu", color="#2ca02c", lw=2)
    plt.title("Eğitim ve Doğrulama Başarısı (%)")
    plt.xlabel("Epoch")
    plt.ylabel("Doğruluk (%)")
    plt.legend()
    plt.grid(True, linestyle="--", alpha=0.6)
    plt.tight_layout()
    plt.savefig(os.path.join(results_dir, "rf_training_curves.png"), dpi=200)
    plt.close()
    
    # Grafik 2: Karmaşıklık Matrisi (Confusion Matrix)
    plt.figure(figsize=(7, 6))
    cm_norm = cm.astype('float') / (cm.sum(axis=1)[:, np.newaxis] + 1e-12)
    plt.imshow(cm_norm, interpolation='nearest', cmap=plt.cm.Blues)
    plt.title("RF Parmak İzi Karmaşıklık Matrisi (Normalleştirilmiş)", fontsize=11, fontweight='bold')
    plt.colorbar()
    tick_marks = np.arange(num_cls)
    short_names = ["ArkaPlan", "DJI_OcuSync", "FPV_FHSS", "WiFi_Control"]
    plt.xticks(tick_marks, short_names, rotation=25, ha="right", fontsize=9)
    plt.yticks(tick_marks, short_names, fontsize=9)
    
    thresh = cm_norm.max() / 2.
    for i in range(num_cls):
        for j in range(num_cls):
            val_str = f"{cm[i, j]}\n({cm_norm[i, j]*100:.1f}%)"
            plt.text(j, i, val_str,
                     horizontalalignment="center",
                     verticalalignment="center",
                     color="white" if cm_norm[i, j] > thresh else "black",
                     fontsize=8)
    plt.ylabel('Gerçek Sınıf', fontsize=10)
    plt.xlabel('Tahmin Edilen Sınıf', fontsize=10)
    plt.tight_layout()
    plt.savefig(os.path.join(results_dir, "rf_confusion_matrix.png"), dpi=200)
    plt.close()
    
    # Grafik 3: SNR Seviyesine Göre Doğruluk Eğrisi (SNR vs Accuracy)
    # SNR aralıklarını grupla (Örn: -5..0, 0..5, 5..10, 10..15, 15..20 dB)
    snr_bins = [(-5, 0), (0, 5), (5, 10), (10, 15), (15, 20)]
    snr_centers = [np.mean(b) for b in snr_bins]
    snr_accs = []
    
    for b_min, b_max in snr_bins:
        mask = (snr_test >= b_min) & (snr_test < b_max)
        if np.sum(mask) > 0:
            sub_acc = np.mean(all_preds[mask] == all_targets[mask])
            snr_accs.append(sub_acc * 100)
        else:
            snr_accs.append(0.0)
            
    plt.figure(figsize=(7, 5))
    plt.plot(snr_centers, snr_accs, marker='o', linewidth=2.5, markersize=8, color='#ff7f0e')
    plt.title("RF Tanıma Doğruluğunun Sinyal-Gürültü Oranına (SNR) Bağlılığı", fontsize=11, fontweight='bold')
    plt.xlabel("SNR (dB)", fontsize=10)
    plt.ylabel("Sınıflandırma Doğruluğu (%)", fontsize=10)
    plt.ylim([40, 105])
    plt.grid(True, linestyle="--", alpha=0.6)
    for x, y_val in zip(snr_centers, snr_accs):
        plt.annotate(f"{y_val:.1f}%", (x, y_val + 2), ha='center', fontsize=9, fontweight='bold')
    plt.tight_layout()
    plt.savefig(os.path.join(results_dir, "rf_accuracy_vs_snr.png"), dpi=200)
    plt.close()
    
    print(f"[+] Tüm analiz grafikleri '{results_dir}/' dizinine kaydedildi.")
    return best_val_acc

if __name__ == "__main__":
    train_rf_model(
        data_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/data",
        model_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/models",
        results_dir="C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/results",
        epochs=20,
        batch_size=64
    )
