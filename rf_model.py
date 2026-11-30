"""
drone_rf_vision_fusion/rf_model.py
=============================================================================
RF İzi Tanıma ve Dron Sınıflandırma Derin Öğrenme Modeli (ResNet-1D / CNN)
- Giriş: (Batch, 2, 1024) -> I (In-Phase) ve Q (Quadrature) kanalları
- Özellik Çıkarıcı: 1 Boyutlu Rezidüel Bloklar (ResNet1D)
- Gömme (Embedding) Katmanı: Sensör Füzyonu için 128-boyutlu RF parmak izi vektörü
- Sınıflandırıcı: 4 sınıf (Arka Plan, DJI OcuSync, FPV FHSS, WiFi Dron)
=============================================================================
"""

import torch
import torch.nn as nn
import torch.nn.functional as F

class ResBlock1D(nn.Module):
    def __init__(self, in_channels, out_channels, stride=1):
        super(ResBlock1D, self).__init__()
        self.conv1 = nn.Conv1d(in_channels, out_channels, kernel_size=5, stride=stride, padding=2, bias=False)
        self.bn1 = nn.BatchNorm1d(out_channels)
        self.relu = nn.ReLU(inplace=True)
        self.conv2 = nn.Conv1d(out_channels, out_channels, kernel_size=5, stride=1, padding=2, bias=False)
        self.bn2 = nn.BatchNorm1d(out_channels)
        
        self.shortcut = nn.Sequential()
        if stride != 1 or in_channels != out_channels:
            self.shortcut = nn.Sequential(
                nn.Conv1d(in_channels, out_channels, kernel_size=1, stride=stride, bias=False),
                nn.BatchNorm1d(out_channels)
            )
            
    def forward(self, x):
        res = self.shortcut(x)
        out = self.relu(self.bn1(self.conv1(x)))
        out = self.bn2(self.conv2(out))
        out += res
        out = self.relu(out)
        return out

class DroneRFFingerprintNet(nn.Module):
    """
    Dron RF İzi ve Tespiti için 1 Boyutlu Derin Rezidüel Ağ (ResNet-1D).
    """
    def __init__(self, in_channels=2, num_classes=4, embedding_dim=128):
        super(DroneRFFingerprintNet, self).__init__()
        
        # Giriş Kök Katmanı
        self.stem = nn.Sequential(
            nn.Conv1d(in_channels, 64, kernel_size=7, stride=2, padding=3, bias=False),
            nn.BatchNorm1d(64),
            nn.ReLU(inplace=True),
            nn.MaxPool1d(kernel_size=3, stride=2, padding=1)
        )
        
        # Rezidüel Aşamalar
        self.layer1 = nn.Sequential(
            ResBlock1D(64, 64),
            ResBlock1D(64, 64)
        )
        self.layer2 = nn.Sequential(
            ResBlock1D(64, 128, stride=2),
            ResBlock1D(128, 128)
        )
        self.layer3 = nn.Sequential(
            ResBlock1D(128, 256, stride=2),
            ResBlock1D(256, 256)
        )
        
        # Havuzlama
        self.global_pool = nn.AdaptiveAvgPool1d(1)
        
        # Füzyon için RF Öznitelik Gömme Katmanı (Feature Embedding)
        self.fc_embed = nn.Sequential(
            nn.Linear(256, embedding_dim),
            nn.BatchNorm1d(embedding_dim),
            nn.ReLU(inplace=True),
            nn.Dropout(p=0.3)
        )
        
        # Sınıflandırıcı Çıkış Katmanı
        self.classifier = nn.Linear(embedding_dim, num_classes)
        
    def forward_features(self, x):
        """Sensör füzyonunda kullanılacak 128 boyutlu RF öznitelik vektörünü döndürür."""
        x = self.stem(x)
        x = self.layer1(x)
        x = self.layer2(x)
        x = self.layer3(x)
        x = self.global_pool(x)
        x = x.flatten(1)
        embed = self.fc_embed(x)
        return embed
        
    def forward(self, x):
        embed = self.forward_features(x)
        logits = self.classifier(embed)
        return logits

def get_rf_model(num_classes=4, embedding_dim=128, device='cpu'):
    model = DroneRFFingerprintNet(num_classes=num_classes, embedding_dim=embedding_dim)
    return model.to(device)

if __name__ == "__main__":
    # Test
    net = get_rf_model()
    dummy_input = torch.randn(8, 2, 1024)
    out_logits = net(dummy_input)
    out_embed = net.forward_features(dummy_input)
    print("Model Mimarisi Başarılı:")
    print("  Giriş Boyutu:    ", dummy_input.shape)
    print("  Logits Boyutu:   ", out_logits.shape)
    print("  Embedding Boyutu:", out_embed.shape)
