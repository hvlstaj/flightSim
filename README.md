# 🦅 Filo Harekat Merkezi (Multi-Aircraft JSBSim & Cesium Simulation)

Bu proje, **Python (JSBSim)** tabanlı aerodinamik uçuş motoru ile **Cesium.js** tabanlı 3D coğrafi görselleştirmeyi birleştiren, gerçek zamanlı ve çoklu uçak (Swarm) destekli bir uçuş simülasyon sistemidir. 

Sistem, F-16 gibi yüksek manevra kabiliyetine sahip savaş uçaklarının uçuş dinamiklerini birebir simüle ederken; kalkış, seyir, yörünge devriyesi (Orbit) ve iniş görevlerini otonom olarak gerçekleştirir.

---

## 🧠 Proje Mantığı ve Mimari (Architecture)

Proje, istemci-sunucu (Client-Server) mimarisine dayanmaktadır. Fizik hesaplamaları arka planda izole bir şekilde çalışırken, görselleştirme web tarayıcısı üzerinden yapılır.

### 1. Arka Plan Uçuş Motoru (Backend - `backend.py`)
* **JSBSim Entegrasyonu:** Her uçak (Viper-1'den Viper-5'e kadar) için RAM üzerinde bağımsız bir `jsbsim.FGFDMExec()` örneği yaratılır. Bu sayede bir uçağın fiziksel durumu diğerini etkilemez.
* **Asenkron WebSocket Sunucusu:** Python `asyncio` ve `websockets` kullanılarak 50Hz hızında telemetri verisi (Enlem, Boylam, İrtifa, Pitch, vb.) yayınlanır.
* **State Machine (Otopilot):** Uçaklar `BEKLEME`, `TAKEOFF`, `CRUISE`, `ORBIT`, `APPROACH` ve `LANDING` fazları arasında otomatik geçiş yapar.

### 2. Görselleştirme (Frontend - `index.html`)
* **Cesium.js 3D Motoru:** Dünya arazi verisi üzerinden uçağın irtifasını 3D görselleştirir.
* **Visual Ground Clamping:** Uçağın MSL irtifası yere yaklaştığında zemin ile asimile edilerek zıplamasız iniş sağlanır.

---

## 🛩️ Otopilot Algoritmaları

* **Fly-Over Orbit:** Hedef merkeze 2 km kala koordinatı alınmış sayar ve santrifüj kuvvetini dengeleyen dairesel devriyeye girer.
* **Exponential Flare:** Uçak 100 ft (30 metre) kala süzülüş hattını bırakır ve burnunu kademeli olarak +5 dereceye kaldırarak yumuşak iniş (flare) sağlar.
* **Lookahead Navigasyonu:** Otopilot doğrudan hedefe değil, uçağın hızı ve mesafesine göre hesaplanan sanal bir ileri noktaya nişan alarak salınımı (yılan kavi hareketi) önler.

---

## 🛠️ Kurulum ve Çalıştırma (Ubuntu)

### 1. Gereksinimler ve Kurulum
Ubuntu terminalinizde gerekli bağımlılıkları yüklemek için:

```bash
# Sistem güncellemeleri
sudo apt update && sudo apt upgrade -y

# Python ve Gerekli Kütüphaneler
sudo apt install python3-pip -y
sudo pip3 install JSBSim websockets asyncio --break-system-packages 
```

### 2. Sunucuları Başlatma
Proje dizininde iki ayrı terminal açın:

**Terminal 1 (Backend - Uçuş Motoru):**
```bash
python3 backend.py
```

**Terminal 2 (Frontend - Web Sunucusu):**
```bash
python3 -m http.server 8000
```
*Tarayıcıda http://localhost:8000 adresine giderek erişebilirsiniz.*

---

## 💻 Terminal Üzerinden Dinamik Görevlendirme
Simülasyon çalışırken terminalden uçaklara anlık görev atayabilirsiniz.

**Format:** `Uçak Kodu, Enlem, Boylam, İrtifa(FT), Hız(KTS), Yarıçap(M)`

**Örnek:**
```text
Viper-2, 39.920770, 32.854110, 15000, 450, 4000
```

---

## 📂 Kod Yapısı
* `backend.py`: Fizik motoru, Otopilot State Machine ve WebSocket sunucusu.
* `index.html`: Cesium.js görselleştirmesi, HUD ve kontrol paneli.
* `rota.json`: Otonom görev ve waypoint yapıları.
* `hurjet.glb`: 3D model (Git LFS ile yönetilir).

---
**Önemli Not:** WSL / Ubuntu sudo şifresi: `kerem1234`
