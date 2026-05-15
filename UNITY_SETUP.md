# Unity Entegrasyon Rehberi

Python simülatöründen gelen uçuş verilerini Unity'de gerçek zamanlı görselleştirme.

```
Python Simulator  ──UDP──▶  Unity Scene
(6-DOF physics)   JSON pkt   (3D UAV model)
```

---

## Mimari

```
stream_to_unity.py
  └─ Simulator.step()  ──▶  UdpSender.send()  ──▶  UDP:5005
                                                         │
                                                    UavReceiver.cs (C#)
                                                         │
                                               Transform.position / rotation
                                                         │
                                              ┌──────────┴──────────┐
                                         FlightHUD.cs          CameraFollow.cs
                                         (telemetri UI)        (kamera takip)
```

---

## Koordinat Sistemi Dönüşümü

| NED (Python) | Unity |
|---|---|
| x (North) | z (Forward) |
| y (East)  | x (Right) |
| z (Down)  | -y (Up) |

Euler açıları:

| NED | Unity |
|---|---|
| φ roll (sağ kanat aşağı = +) | Z rotation (+) |
| θ pitch (burun yukarı = +) | X rotation (negatif olarak) |
| ψ yaw (saat yönü = +) | Y rotation (+) |

---

## Adım Adım Unity Kurulumu

### 1. Yeni Proje Oluştur

- Unity Hub → New Project → **3D (URP)** şablonu seç
- İsim: `UAV-Visualizer`

---

### 2. UAV Modeli Ekle

**Seçenek A — Kendi modelini import et:**
- Assets → Import New Asset → `.fbx` / `.obj` dosyasını sürükle
- Sahnede instantiate et, `UAV_Root` adını ver

**Seçenek B — Placeholder (hızlı başlangıç):**
- Hierarchy → Create → 3D Object → **Cylinder** (gövde)
- Üstüne iki **Cube** ekle (kanatlar), parent: `UAV_Root`
- UAV_Root'u z-ekseninde 90° döndür (burun öne baksın)

---

### 3. C# Scriptlerini Ekle

`unity_scripts/` klasöründeki 4 `.cs` dosyasını Unity projesinin `Assets/Scripts/` klasörüne kopyala:

```
Assets/
└── Scripts/
    ├── UavReceiver.cs
    ├── FlightHUD.cs
    ├── CameraFollow.cs
    └── AltitudeTrail.cs
```

---

### 4. UavReceiver Bağla

1. Hierarchy'de `UAV_Root` objesini seç
2. Inspector → **Add Component** → `Uav Receiver`
3. Ayarlar:
   - **Listen Port:** `5005`
   - **Scale Metres To Units:** `1.0` (büyük harita için `10.0` dene)
   - **Position Lerp Speed:** `20`
   - **Rotation Slerp Speed:** `20`

---

### 5. Kamera Bağla

1. Hierarchy'de `Main Camera`'yı seç
2. Inspector → **Add Component** → `Camera Follow`
3. **Target** alanına `UAV_Root`'u sürükle
4. Offset: `(0, 5, -15)` önerilir

---

### 6. HUD (Opsiyonel)

1. Hierarchy → Create → **UI → Canvas**
2. Canvas altında → Create → **UI → Legacy → Text**
3. Text objesini seç:
   - Anchor: sol üst köşe
   - Font size: 14, renk: beyaz
   - Rect Transform: genişlet
4. Hierarchy'de boş bir GameObject oluştur, adı `HUDManager`
5. Add Component → `Flight HUD`
6. **Receiver** alanına `UAV_Root`'u sürükle
7. **Hud Text** alanına Text objesini sürükle

---

### 7. Trail (Kuyruk İzi — Opsiyonel)

1. `UAV_Root` seç → Add Component → **Trail Renderer** (Unity built-in)
2. Ayarlar:
   - Time: `10`
   - Width: `0.5`
   - Min Vertex Distance: `0.5`
3. Add Component → `Altitude Trail`
4. **Min Altitude / Max Altitude** değerlerini sahne ölçeğine göre ayarla

---

### 8. Zemin (Opsiyonel)

- Hierarchy → Create → **3D Object → Plane**
- Scale: `(200, 1, 200)` → 2 km × 2 km zemin
- Yeşil/kahverengi materyal ekle

---

## Çalıştırma

### Terminal 1 — Unity

- Unity'de **Play** butonuna bas
- Console'da `[UavReceiver] Listening on UDP port 5005` görünmeli

### Terminal 2 — Python

```bash
# Temel kullanım
python3 stream_to_unity.py

# Senaryo seç
python3 stream_to_unity.py --scenario orbit

# 2× hızda oynat
python3 stream_to_unity.py --timescale 2.0

# Uzak Unity (farklı bilgisayar)
python3 stream_to_unity.py --host 192.168.1.42
```

---

## Sorun Giderme

| Belirti | Çözüm |
|---|---|
| UAV hareket etmiyor | Unity Play modunda mısın? Console'da hata var mı? |
| `[UavReceiver] Listening...` yok | Portu başka uygulama kullanıyor — `--port 5006` dene |
| Konum doğru ama rotasyon yanlış | `scaleMetresToUnits` değerini kontrol et |
| macOS'ta `firewall blocked` | Sistem Tercihleri → Güvenlik → Unity'e izin ver |
| UAV çok küçük/büyük | `scaleMetresToUnits` değerini artır/azalt |

---

## Parametreler

```bash
python3 stream_to_unity.py --help

--host         UDP hedef IP (default: 127.0.0.1)
--port         UDP portu (default: 5005)
--scenario     straight | square | triangle | orbit | figure8
--altitude     Başlangıç irtifası metre (default: 500)
--speed        Hava hızı m/s (default: 30)
--duration     Toplam süre saniye (default: 300)
--timescale    Oynatma hızı çarpanı (default: 1.0)
--dt           Simülasyon adımı saniye (default: 0.02)
```
