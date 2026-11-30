"""
drone_rf_vision_fusion/vision_module.py
=============================================================================
Görüntü İşleme ve Optik Dron Tespit Modülü (Computer Vision Pipeline)
- Sentetik / Gerçekçi Test Sahneleri Üretimi:
  * Senaryo 1: Açık hava + Dron mevcut (Net tespit)
  * Senaryo 2: Sisli / Gece hava + Dron mevcut (Optik kısıt, düşük kontrast)
  * Senaryo 3: Açık hava + Kuş mevcut (Görsel Yanlış Alarm / False Alarm)
  * Senaryo 4: Boş gökyüzü / Dronsuz (Arka plan)
- Optik Dedektör (DroneVisionDetector):
  * Kontur, kontrast ve morfolojik analiz ile hedef tespiti
  * Sınır kutusu (Bounding Box) çıkarma: [x1, y1, x2, y2]
  * Görsel güven skoru: P_vision in [0.0, 1.0]
  * Sahne Kalite İndeksi: Q_vision (Sis/Karanlık değerlendirmesi)
  * 128 boyutlu görsel özellik vektörü (Visual Embedding)
=============================================================================
"""

import os
import cv2
import numpy as np
import torch
import torch.nn as nn

class DroneVisionDetector:
    def __init__(self, embedding_dim=128):
        self.embedding_dim = embedding_dim
        # Deterministik öznitelik projeksiyon matrisi
        np.random.seed(42)
        self.proj_matrix = np.random.randn(64, embedding_dim).astype(np.float32) / np.sqrt(64)
        
    def assess_scene_quality(self, image_bgr):
        """
        Görüş kalitesini (Sis, aydınlatma, kontrast, bulanıklık) değerlendirir:
        Q_vision: 1.0 (Mükemmel görüş) -> 0.1 (Ağır sis / karanlık)
        """
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        # Kontrast aralığı
        contrast = float(gray.std())
        # Bulanıklık / Keskinlik (Laplacian varyansı)
        lap_var = float(cv2.Laplacian(gray, cv2.CV_64F).var())
        
        # Normalize kalite skoru
        quality = min(1.0, max(0.15, (contrast / 50.0) * 0.5 + min(1.0, lap_var / 300.0) * 0.5))
        return quality
        
    def detect(self, image_bgr):
        """
        Görüntü üzerinde dron/nesne tespiti yapar.
        Çıktı:
          - detected: bool
          - confidence: float [0, 1]
          - bbox: [x1, y1, x2, y2] veya None
          - quality: float [0.1, 1.0]
          - embedding: np.ndarray (128,)
        """
        quality = self.assess_scene_quality(image_bgr)
        h, w = image_bgr.shape[:2]
        gray = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
        
        # Gökyüzü arka planından ayrılan nesneleri yakalamak için adaptif eşikleme
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        thresh = cv2.adaptiveThreshold(blurred, 255, cv2.ADAPTIVE_THRESH_GAUSSIAN_C, 
                                        cv2.THRESH_BINARY_INV, 25, 8)
        
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        
        best_bbox = None
        max_score = 0.0
        target_patch = None
        
        for cnt in contours:
            area = cv2.contourArea(cnt)
            # Dron/hedef boyutu filtresi
            if 80 < area < 50000:
                x, y, bw, bh = cv2.boundingRect(cnt)
                aspect_ratio = float(bw) / float(bh)
                if 0.3 <= aspect_ratio <= 4.5:
                    roi = gray[y:y+bh, x:x+bw]
                    if roi.size > 0:
                        local_contrast = float(np.max(gray) - np.mean(roi)) / 255.0
                        # Görsel güven skoru formülü
                        score = min(0.95, (local_contrast * 4.5) * (0.35 + 0.65 * quality))
                        if score > max_score:
                            max_score = score
                            best_bbox = [x, y, x + bw, y + bh]
                            target_patch = roi
                            
        detected = (max_score >= 0.40)
        confidence = float(max_score) if detected else float(max_score * 0.4)
        
        # 128 boyutlu görsel embedding üret
        if target_patch is not None and target_patch.size > 0:
            resized = cv2.resize(target_patch, (8, 8)).flatten().astype(np.float32) / 255.0
            embed = np.dot(resized, self.proj_matrix)
            embed = embed / (np.linalg.norm(embed) + 1e-12)
        else:
            embed = np.zeros(self.embedding_dim, dtype=np.float32)
            
        return {
            "detected": detected,
            "confidence": confidence,
            "bbox": best_bbox,
            "quality": quality,
            "embedding": embed
        }

def generate_synthetic_vision_scenes(output_dir="data/vision_scenes"):
    """
    Farklı senaryoları simüle eden sentetik optik test görüntüleri üretir:
    1. clear_drone: Net havada dron
    2. fog_drone: Ağır sis altında dron (Optik zayıf)
    3. clear_bird: Havada uçan kuş (Optik yanlış alarm adayı)
    4. empty_sky: Temiz boş gökyüzü
    """
    os.makedirs(output_dir, exist_ok=True)
    w, h = 640, 480
    scenes = {}
    
    # 1. Boş Gökyüzü (Empty Sky)
    sky = np.zeros((h, w, 3), dtype=np.uint8)
    for y in range(h):
        # Gradyan mavi gökyüzü
        b = int(240 - (y / h) * 40)
        g = int(200 - (y / h) * 50)
        r = int(140 - (y / h) * 60)
        sky[y, :] = [b, g, r]
    empty_path = os.path.join(output_dir, "scene_empty_sky.jpg")
    cv2.imwrite(empty_path, sky)
    scenes["empty_sky"] = empty_path
    
    # 2. Net Havada Dron (Clear Sky with Drone)
    drone_sky = sky.copy()
    dx, dy = 320, 200
    # Dron gövdesi
    cv2.ellipse(drone_sky, (dx, dy), (45, 18), 0, 0, 360, (50, 50, 50), -1)
    # Kollar
    cv2.line(drone_sky, (dx - 40, dy - 10), (dx - 70, dy - 25), (40, 40, 40), 5)
    cv2.line(drone_sky, (dx + 40, dy - 10), (dx + 70, dy - 25), (40, 40, 40), 5)
    cv2.line(drone_sky, (dx - 40, dy + 10), (dx - 70, dy + 25), (40, 40, 40), 5)
    cv2.line(drone_sky, (dx + 40, dy + 10), (dx + 70, dy + 25), (40, 40, 40), 5)
    # Rotorlar
    for rx, ry in [(dx - 70, dy - 25), (dx + 70, dy - 25), (dx - 70, dy + 25), (dx + 70, dy + 25)]:
        cv2.ellipse(drone_sky, (rx, ry), (22, 5), 0, 0, 360, (20, 20, 20), -1)
    # Kamera gimbali
    cv2.circle(drone_sky, (dx, dy + 14), 10, (30, 30, 30), -1)
    clear_drone_path = os.path.join(output_dir, "scene_clear_drone.jpg")
    cv2.imwrite(clear_drone_path, drone_sky)
    scenes["clear_drone"] = clear_drone_path
    
    # 3. Sisli Havada Dron (Foggy Sky with Drone)
    # Ağır sis katmanı (Düşük kontrast, beyazımsı bulanıklık)
    fog_layer = np.ones((h, w, 3), dtype=np.uint8) * 215
    foggy_drone = cv2.addWeighted(drone_sky, 0.22, fog_layer, 0.78, 0)
    # İlave bulanıklık
    foggy_drone = cv2.GaussianBlur(foggy_drone, (9, 9), 0)
    fog_path = os.path.join(output_dir, "scene_fog_drone.jpg")
    cv2.imwrite(fog_path, foggy_drone)
    scenes["fog_drone"] = fog_path
    
    # 4. Kuş (Bird - Visual False Alarm)
    bird_sky = sky.copy()
    bx, by = 280, 180
    # Kanat çırpan kuş şekli (Koyu renkli, gökyüzünde belirgin)
    pts = np.array([[bx - 45, by - 16], [bx - 15, by], [bx, by + 6], [bx + 15, by], [bx + 45, by - 16],
                    [bx + 15, by + 6], [bx, by + 12], [bx - 15, by + 6]], np.int32)
    cv2.fillPoly(bird_sky, [pts], (20, 20, 20))
    # Kuş gövdesi
    cv2.ellipse(bird_sky, (bx, by + 4), (16, 7), 0, 0, 360, (15, 15, 15), -1)
    bird_path = os.path.join(output_dir, "scene_bird_false_alarm.jpg")
    cv2.imwrite(bird_path, bird_sky)
    scenes["bird_false_alarm"] = bird_path
    
    print(f"[+] 4 adet sentetik optik test sahnesi '{output_dir}/' dizinine kaydedildi.")
    return scenes

if __name__ == "__main__":
    scenes = generate_synthetic_vision_scenes("C:/Users/Emine Nil/.gemini/antigravity/scratch/drone_rf_vision_fusion/data/vision_scenes")
    detector = DroneVisionDetector()
    for name, path in scenes.items():
        img = cv2.imread(path)
        res = detector.detect(img)
        print(f"Sahne [{name}]: Detected={res['detected']}, Conf={res['confidence']:.2f}, Qual={res['quality']:.2f}, BBox={res['bbox']}")
