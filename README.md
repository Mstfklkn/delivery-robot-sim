# ADR-1 · Otonom Teslimat Robotu Simülatörü

**🌐 Dil / Language:** Türkçe · [English](README.en.md)

[![CI](https://github.com/Mstfklkn/delivery-robot-sim/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/Mstfklkn/delivery-robot-sim/actions/workflows/ci.yml)
![Three.js](https://img.shields.io/badge/-Three.js-000000?logo=threedotjs&logoColor=white)
![Vite](https://img.shields.io/badge/-Vite-646CFF?logo=vite&logoColor=white)
![JavaScript](https://img.shields.io/badge/-JavaScript-F7DF1E?logo=javascript&logoColor=black)
![Arduino](https://img.shields.io/badge/-Arduino%20Uno-00878F?logo=arduino&logoColor=white)
![C++](https://img.shields.io/badge/-C%2B%2B11-00599C?logo=cplusplus&logoColor=white)
![Vitest](https://img.shields.io/badge/-Vitest-6E9F18?logo=vitest&logoColor=white)
![Playwright](https://img.shields.io/badge/-Playwright-2EAD33?logo=playwright&logoColor=white)
![Node](https://img.shields.io/badge/-Node%2020%2B-5FA04E?logo=nodedotjs&logoColor=white)

**Depoda paket taşıyan, çizgi izleyen bir teslimat robotunun etkileşimli 3B simülasyonu ve
gerçek robot için iki Arduino Uno firmware'i.**

[![Demo: depo ağında tam bir teslimat görevi, 4× hız](docs/media/demo-preview.gif)](demo.mp4)

▶ **Demo videosu:** [`demo.mp4`](demo.mp4) (86 s). Depo ağında tam bir görevi gösterir:
paketi alma, taşıma, teslim etme ve END istasyonuna dönüş. Arduino 2 · LCD paneli de
görünür. Yukarıdaki animasyon aynı kaydın 4× hızlı hâlidir. Kayıttaki her şey
simülasyondur.

Bu depo iki katmandan oluşur:

| Katman | İçinde ne var | Nasıl kullanılır |
|---|---|---|
| **Simülasyon** (`src/`) | Three.js depo sahnesi, diferansiyel sürüşlü robot, LDR ve HC-SR04 sensörleri, güvenlik katmanları, grafik navigasyon, paket alma ve teslim, Arduino 2 LCD paneli | `npm run dev` ile tarayıcıda açılır |
| **Firmware** (`firmware/`) | Arduino 1: robot kontrolcüsü. Arduino 2: 16×2 LCD telemetri ekranı. Tinkercad'e yapıştırılacak tek dosyalık sketch'ler | Uno için derlenir (`npm run firmware:compile`), Tinkercad'e veya karta yüklenir |

> **Proje durumu: Faz 7 ile kapatıldı.** Yedi fazın hepsi **yazılım düzeyinde** tamamlandı.
> Testler, firmware host testleri, golden replay, E2E testleri ve Uno derlemesi geçiyor.
> **İki firmware de henüz Tinkercad'de veya gerçek donanımda çalıştırılmadı.** Ayrıntılar
> [final proje raporunda](docs/FINAL_PROJECT_REPORT.md).

---

## İçindekiler

1. [Hızlı bakış](#hızlı-bakış)
2. [Gereksinimler](#gereksinimler)
3. [Kurulum](#kurulum)
4. [5 dakikada başlangıç](#5-dakikada-başlangıç)
5. [Kontroller](#kontroller)
6. [Fazlar ve durum](#fazlar-ve-durum)
7. [Güvenlik mimarisi](#güvenlik-mimarisi)
8. [Arduino firmware'i](#arduino-firmwarei)
9. [Telemetri protokolü](#telemetri-protokolü)
10. [Testler](#testler)
11. [Doğrulama durumu](#doğrulama-durumu)
12. [Sık karşılaşılan sorunlar](#sık-karşılaşılan-sorunlar)
13. [Belgeler](#belgeler)

---

## Hızlı bakış

```
delivery-robot-sim/
├── demo.mp4            86 s demo videosu (simülasyon kaydı)
├── index.html          Uygulama sayfası
├── src/                Three.js simülasyonu
│   ├── simulation/     Sabit adımlı döngü (1/120 s), fizik, World.js (adım kancası sırası)
│   ├── robot/          Robot, L293D + DC motorlar, SG90 tutucu, çizgi izleyici, kontrol hakemi
│   ├── sensors/        LDR, istasyon işareti algılayıcı, HC-SR04
│   ├── safety/         Acil durdurma ve engel güvenliği
│   ├── navigation/     Grafik, rota planlayıcı, kavşak algılama, manevralar, görevler
│   ├── packages/       Paket, tutma modeli, alma / teslim, teslim görevi durum makinesi
│   ├── telemetry/      Arduino 1 → 9600 baud kablo → Arduino 2 telemetri zinciri (Faz 7)
│   ├── environment/    Pist, rotalar, engeller, depo
│   ├── render/         Three.js görselleri (durumu yalnızca okur)
│   └── ui/, app/       Pano, paneller, operatör komutları
├── firmware/
│   ├── arduino1/       Robot kontrolcüsü: C++11 başlık modülleri + ince sketch
│   ├── arduino2/       LCD telemetri ekranı
│   ├── dist/           Tinkercad'e yapıştırılacak tek dosyalık sketch'ler
│   ├── test/, test_arduino2/, test_replay/   C++ host testleri ve golden replay senaryoları
│   └── tools/          bundle, Uno derlemesi, host test koşucusu
├── tests/              unit/, integration/ (Vitest), e2e/ (Playwright)
└── docs/               Firmware belgeleri, Tinkercad yol haritası, final raporu, medya
```

Git dışı, çalışma sırasında oluşan klasörler: `node_modules/`, `dist/`, `coverage/`,
`test-results/`, `firmware/build/`.

---

## Gereksinimler

| Ne | Neden | Gerekli mi |
|---|---|---|
| **Node.js 20+** ve npm | Simülasyon, Vitest, build | Evet |
| Modern tarayıcı (WebGL) | Simülasyonu açmak | Evet |
| C++ derleyici (`clang++` veya `g++`) | Firmware host testleri (`npm test`) | Testler için |
| `arduino-cli` (`brew install arduino-cli`) | Uno derlemesi | Yalnızca `firmware:compile` için |
| Chromium (Playwright) | E2E testleri | Yalnızca `test:e2e` için |

---

## Kurulum

```bash
git clone https://github.com/Mstfklkn/delivery-robot-sim.git
cd delivery-robot-sim
npm ci                      # kilit dosyasına göre birebir kurulum
npm run dev                 # http://localhost:5173
```

Paketli depo sahnesi için **http://localhost:5173/?scene=network** adresini açın. Düz adres
(`/`) Faz 2'nin paketsiz çizgi rotasını açar.

İsteğe bağlı kurulumlar:

```bash
npx playwright install chromium    # E2E testleri için, bir kez
npm run firmware:setup             # Uno derlemesi için sabitlenmiş AVR araç zinciri, bir kez
```

---

## 5 dakikada başlangıç

1. `npm run dev` ve http://localhost:5173/?scene=network
2. **Packages** panelinde **Start delivery**. Robot PICKUP'a gider, paketi alır, DELIVERY'ye
   bırakır ve END'e döner. Üstteki ilerleme çubuğu START › PICKUP › GRAB › TRANSPORT ›
   DELIVERY › RELEASE › END adımlarını gösterir.
3. **Arduino 2 · LCD** panelinde ekranın `TO PICKUP`, `PICKING UP`, `PKG SECURED` …
   `COMPLETED` diye değiştiğini izleyin. **D4 · next screen** ile 5 ekran arasında geçin.
4. Güvenliği deneyin:
   * `B` robotun önüne engel koyar. Robot 15 cm'de durma kararı verir ve yaklaşık 12–14 cm'de
     durur. Engel kalkınca devam eder.
   * `Esc` acil durdurmadır. Görev iptal olur; LCD'nin ana ekranında `ABORTED`, Events ekranında
     `E-STOP` görünür.
5. Bağlantıyı deneyin: **Cut link**'e basın. 1,5 s sonra LCD'de `NO LINK` yazar.
   **Restore link** ile kendiliğinden toparlanır.

---

## Kontroller

| Tuş | İşlev | Tuş | İşlev |
|---|---|---|---|
| `W` / `↑` | ileri | `S` / `↓` | geri |
| `A` / `←` | sola dön | `D` / `→` | sağa dön |
| `L` | çizgi izlemeyi başlat / durdur | `Space` | normal durdurma (mandallı değil) |
| **`Esc` / `X`** | **ACİL DURDURMA (mandallı)** | `B` | 45 cm öne test engeli koy |
| `G` | tutucuyu aç / kapat (elle test) | `R` | START istasyonuna ve başlangıç paketlerine dön (E-stop'u temizlemez) |
| `P` | duraklat / devam | `V` | sensör görselleri |
| `C` | kamera: takip → serbest → kovalama → üstten | | |

Fare: sürükleyerek döndürün, tekerlekle yakınlaştırın. E-stop yalnızca panelden onaylı bir
sıfırlamayla kalkar ve hiçbir şeyi kendiliğinden yeniden başlatmaz.

---

## Fazlar ve durum

| Faz | Kapsam | Durum |
|---|---|---|
| 1 | Vite/Three.js temeli, depo, robot modeli, diferansiyel sürüş, klavye | **tamam** |
| 2 | Pist geometrisi, sanal LDR'ler, çizgi izleme (SIMPLE/PID), işaret algılama | **tamam** |
| 3 | HC-SR04 ışın izleme, engeller, engel durdurma ve devam, güvenlik hakemi, acil durdurma | **tamam** |
| 4 | Grafik navigasyon: kavşak kararları, rota planlama, yeniden yönlendirme, çıkmaz sokaklar | **tamam** |
| 5 | Paketler, tutucu temas modeli, alma / taşıma / teslim, teslim görevi durum makinesi | **tamam** |
| 6 | Arduino 1 firmware'i: çizgi izleme, rota, HC-SR04 güvenliği, tutucu, görev FSM, telemetri, EEPROM kalibrasyonu | **yazılımda tamam**: 110 host testi, Uno'ya derlendi (%74 flash) |
| 7 | Arduino 2 LCD telemetri ekranı ve telemetri zincirinin simülasyona entegrasyonu | **yazılımda tamam**: 39 host testi, golden replay, Uno'ya derlendi (%37 flash) |

Faz 6 ve 7, Tinkercad'de ve donanımda henüz çalıştırılmadı (bkz.
[Doğrulama durumu](#doğrulama-durumu)).

---

## Güvenlik mimarisi

Her motor komutu tek bir yoldan geçer: `ControlArbiter.submit()`. Bir test, kaynak kodu
tarayarak bunu zorunlu kılar. Öncelik sırası, en yüksekten başlayarak:

| # | Katman | Ne zaman engeller | Nasıl kalkar |
|---|---|---|---|
| 1 | **Acil durdurma** | Her zaman, her kaynaktan gelen hareket komutunu | Yalnızca onaylı sıfırlamayla |
| 2 | **Engel güvenliği** (HC-SR04) | Engel ≤ 15 cm, sensör arızası, açılışta yol doğrulanana kadar | Engel ≥ 20 cm ve art arda 3 temiz okuma |
| 3 | **Kontrol kaynağı** | Sahibi olmayan kaynağın komutlarını (MANUAL / AUTONOMOUS / ARDUINO) | Mod değişimi; motorlar önce durur |
| 4 | **Motor kontrolcüsü** | — (hızlanma sınırı, yön değişiminde sıfırdan geçiş) | — |

---

## Arduino firmware'i

| | Arduino 1 — robot kontrolcüsü | Arduino 2 — LCD telemetri ekranı |
|---|---|---|
| Görev | Çizgi izleme, rota kararları, engel güvenliği, tutucu, görev durum makinesi, telemetri | Telemetriyi ayrıştırır, bağlantıyı izler, 5 ekran gösterir |
| Bellek | 23.890 B flash (%74,1) · 985 B SRAM (%48,1) | 11.886 B flash (%36,8) · 791 B SRAM (%38,6) |
| Tinkercad dosyası | `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` | `firmware/dist/arduino2_tinkercad/arduino2_tinkercad.ino` |
| Belge | [docs/ARDUINO1_FIRMWARE.md](docs/ARDUINO1_FIRMWARE.md) | [docs/ARDUINO2_TELEMETRY.md](docs/ARDUINO2_TELEMETRY.md) |

**Arduino 1 pinleri:**

| Pin | Kullanım | Pin | Kullanım |
|---|---|---|---|
| A0 / A1 | sol / sağ LDR | D8 | SG90 servo |
| A3 | telemetri TX → Arduino 2 D2 | D9 / D10 | durum LED'i / buzzer |
| A4 / A5 | isteğe bağlı E-stop / paket anahtarı | D3 / D11 | L293D EN1 / EN2 (PWM) |
| D2 | start düğmesi | D4–D7 | L293D IN1–IN4 |
| D12 / D13 | HC-SR04 TRIG / ECHO | D0 / D1 | USB seri, 115200 (tanılama) |

**Arduino 2 pinleri:**
* D2: telemetri RX;
* D8 / D9: LCD RS / E;
* D10–D13: LCD D4–D7;
* D4: ekran düğmesi (GND'ye).

Firmware'de `delay()`, dinamik bellek ve `String` kullanılmaz. Tüm zamanlama `millis()` ile
yapılır. Modüller donanımdan bağımsızdır; bilgisayarda host testleriyle denenir.

> Tinkercad'e yüklemeden önce **devreyi çoğaltın** (Duplicate) ve kopyada çalışın.

---

## Telemetri protokolü

Tek yönlü bağlantı: Arduino 1 A3 → Arduino 2 D2, 9600 baud. ASCII, satır başına bir
çerçeve.

| Çerçeve | Anlam | Sıklık |
|---|---|---|
| `S:<DURUM>` | Görev durumu (11 ad) | Her değişimde, açılışta ve her 2 s'de |
| `E:<OLAY>` | Olay (38 ad, ör. `E:OBSTACLE`, `E:ESTOP`) | Olay anında |
| `D:<sol>,<sağ>,<mesafe>` | Ham LDR'ler (0–1023) ve mesafe (cm; `-1` yankı yok, `-2` arıza) | 250 ms |
| `H` | Kalp atışı | 500 ms |

Arduino 2, 1,5 s boyunca geçerli çerçeve almazsa `NO LINK` gösterir ve bağlantı gelince
kendiliğinden toparlanır. Eski değerleri asla canlı göstermez. Simülasyondaki LCD paneli
aynı mantığı çalıştırır.

---

## Testler

```bash
npm test                   # Vitest + Arduino 1 ve Arduino 2 host testleri + golden replay
npm run test:js            # yalnızca Vitest
npm run test:coverage      # Vitest + kapsam raporu
npm run test:e2e           # Playwright tarayıcı testleri
npm run test:firmware      # yalnızca C++ host testleri ve golden replay
npm run firmware:check     # Tinkercad bundle'ları güncel mi
npm run firmware:compile   # iki sketch'i Uno için derle, flash / SRAM raporla
npm run build              # üretim build'i
npm run validate           # CI'ın çalıştırdığı her şey
```

Son doğrulamanın sonuçları:

| Test | Sonuç |
|---|---|
| Vitest (birim + entegrasyon) | 562 / 562, 48 dosya · kapsam %97,2 |
| Arduino 1 host testleri | 110 test · 570 kontrol |
| Arduino 2 + bağlantı host testleri | 39 test · 196.299 kontrol |
| Golden replay (C++ firmware ↔ JS port) | 7 senaryo · 0 uyuşmazlık |
| Playwright E2E | 30 / 30 |

E2E testlerindeki bekleme süreleri **simülasyon zamanıyla** ölçülür, bu yüzden yavaş bir
bilgisayar sonucu değiştirmez. Golden replay aynı senaryoyu derlenmiş firmware'den ve
tarayıcıdaki port'tan geçirip iki çıktının birebir aynı olduğunu doğrular.

---

## Doğrulama durumu

| Ne | Durum |
|---|---|
| Yazılım testleri, golden replay, E2E | ✅ yapıldı, geçti |
| Arduino Uno için derleme (iki sketch) | ✅ yapıldı, başarılı |
| Tarayıcı simülasyonunda çalıştırma | ✅ yapıldı |
| Tinkercad'de çalıştırma | ❌ **yapılmadı** · elle test listesi: [ARDUINO2_TELEMETRY.md § 8](docs/ARDUINO2_TELEMETRY.md) |
| Gerçek donanımda çalıştırma | ❌ **yapılmadı** · kontrol listesi: [final rapor § 17](docs/FINAL_PROJECT_REPORT.md) |

Simülasyondaki robotu firmware'in C++ kodu değil, simülatörün kendi denetleyicileri sürer.
Firmware'den port edilen ve onunla karşılaştırılan kısım telemetri ve LCD yoludur.

---

## Sık karşılaşılan sorunlar

| Belirti | Çözüm |
|---|---|
| Sahnede paket veya teslim yeri yok | Düz adres çizgi rotasını açar; **`/?scene=network`** kullanın ya da Navigation panelindeki *Scene* seçicisinden *Warehouse network* seçin |
| `npm run dev`: `Found another Vite dev process` | Başka bir dev sunucusu çalışıyor: `lsof -nP -iTCP:5173 -sTCP:LISTEN` ile bulun ve kapatın; ya da o sunucunun adresini kullanın |
| `npm run test:e2e`: `config.webServer was not able to start` | Aynı sebep: E2E kendi sunucusunu (5174) açar; çalışan dev sunucusunu kapatın |
| `npm warn install-scripts … fsevents` | Zararsız; macOS dosya izleme paketinin kurulum betiği onaylanmamış |
| `npm install` sonrası `package.json`'a `npm` / `run` eklendi | Komutlar tek satırda birleşmiş (`npm install npm run dev`); `npm uninstall npm run` ile geri alın |
| `firmware:compile`: `arduino-cli` bulunamadı | `brew install arduino-cli`, sonra bir kez `npm run firmware:setup` |
| E2E: Chromium yok | `npx playwright install chromium` |
| `firmware:check` başarısız | Firmware kaynağı değişmiş: `npm run firmware:bundle` ve değişikliği commit'leyin |
| LCD panelinde `NO LINK` | *Cut link* basılı kalmış olabilir: **Restore link** |
| Robot hareket etmiyor | E-stop mandallı (üstte kırmızı) ya da önünde engel var; Safety panelindeki *Blocked by* satırına bakın |

---

## Belgeler

| Belge | İçerik |
|---|---|
| [docs/FINAL_PROJECT_REPORT.md](docs/FINAL_PROJECT_REPORT.md) | Final proje raporu: mimari, fazlar, test sonuçları, bellek, sınırlamalar, doğrulama durumu (Türkçe) |
| [README.en.md](README.en.md) | Ayrıntılı İngilizce README: tüm fazlar, parametreler, fizik modeli, bilinen sınırlamalar (İngilizce) |
| [docs/ARDUINO1_FIRMWARE.md](docs/ARDUINO1_FIRMWARE.md) | Arduino 1: mimari, durum makinesi, pinler, kalibrasyon, Tinkercad kurulumu (İngilizce) |
| [docs/ARDUINO2_TELEMETRY.md](docs/ARDUINO2_TELEMETRY.md) | Arduino 2: protokol, LCD ekranları, simülasyon eşlemesi, testler, Tinkercad test listesi (İngilizce) |
| [docs/TINKERCAD_AUTONOMY_ROADMAP.md](docs/TINKERCAD_AUTONOMY_ROADMAP.md) | Tinkercad devresi ve otonomi yol haritası (İngilizce) |
