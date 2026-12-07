# ADR-1 Otonom Teslimat Robotu — Final Proje Raporu

**Depo:** `github.com/Mstfklkn/delivery-robot-sim` · **Kapsam:** Faz 1–7 · **Durum:** proje
kapatıldı (Faz 8 yok)

> **Doğrulama durumu — özet**
>
> | Ne | Durum |
> |---|---|
> | Yazılım testleri (Vitest birim/entegrasyon, C++ host testleri, golden replay, Playwright E2E) | **Yapıldı, geçti** (§ 12) |
> | Arduino Uno (ATmega328P) için derleme, iki sketch | **Yapıldı, başarılı** (§ 13–14) |
> | Tarayıcı simülasyonunda çalıştırma | **Yapıldı** (otomatik testlerle) |
> | Tinkercad'de çalıştırma | **Yapılmadı** (§ 16) |
> | Fiziksel donanımda çalıştırma | **Yapılmadı** (§ 17) |
>
> Bu rapordaki her "doğrulandı" ifadesi **yazılım** doğrulamasını anlatır. Tinkercad veya
> gerçek donanım üzerinde hiçbir test yapılmamıştır.

---

## 1. Projenin tanıtımı ve hedefleri

ADR-1, bir depo içinde paket taşıyan, diferansiyel sürüşlü küçük bir teslimat robotudur.
Proje iki parçadan oluşur:

1. **Etkileşimli 3B simülasyon** (Three.js + Vite). Robot, sensörleri, depo ortamı ve
   paketler fizik tabanlı olarak modellenir. Robot tarayıcıda elle ya da otonom olarak
   sürülebilir.
2. **Gerçek robot için Arduino firmware'i.** İki Arduino Uno vardır:
   * **Arduino 1** robotu yönetir: çizgi izleme, rota, güvenlik, tutucu ve görev durum makinesi.
   * **Arduino 2** Arduino 1'den gelen telemetriyi 16×2 LCD ekranda gösterir.

Simüle edilen donanım, Tinkercad devresine karşılık gelir:
* iki LDR çizgi sensörü;
* HC-SR04 ultrasonik mesafe sensörü;
* L293D sürücülü iki TT redüktörlü motor;
* SG90 servolu tutucu;
* 16×2 karakter LCD.

**Hedefler**
* Robotun davranışını önce simülasyonda güvenli ve tekrarlanabilir biçimde geliştirmek ve test
  etmek.
* Aynı davranışı Arduino Uno'nun sınırlarına (32 KB flash, 2 KB SRAM) uyan firmware'e
  taşımak.
* Güvenliği her katmanda öncelikli tutmak: acil durdurma, engel durdurma, sensör arızası.
* Donanımda doğrulanmamış hiçbir özelliği "test edildi" olarak raporlamamak.

## 2. Sistem mimarisi

```
┌──────────────────────── Tarayıcı simülasyonu (Three.js + Vite) ────────────────────────┐
│  Simulation (sabit adım 1/120 s) — adım kancaları öncelik sırasıyla:                    │
│   WORLD 0 → SAFETY 10 → AUTONOMY 20 → PACKAGES 25 → MANUAL 30 → TELEMETRY 40 → Robot     │
│                                                                                         │
│  sensors/ (LDR, HC-SR04)  safety/  navigation/  packages/  robot/ (motor, tutucu)       │
│  telemetry/ (simüle Arduino 1 telemetrisi → 9600 baud kablo modeli → simüle Arduino 2) │
│  render/ + ui/ (yalnızca okur; durumu asla geri yazmaz)                                 │
└─────────────────────────────────────────────────────────────────────────────────────────┘

┌──────── Arduino 1 (robot kontrolcüsü) ────────┐   A3 TX ══ 9600 baud ══► D2 RX   ┌──── Arduino 2 (ekran) ────┐
│ LDR'ler, HC-SR04, L293D, SG90, düğme, E-stop  │   tek yönlü, ASCII satırlar       │ ayrıştırıcı, bağlantı     │
│ RobotController → güvenlik hakemi → motorlar  │   S: E: D: H                      │ izleyici, 5 ekran, D4     │
└───────────────────────────────────────────────┘                                  └────────────────────────────┘
```

**Temel ilkeler**
* **Başsız çekirdek.** Fizik, sensörler, kontrolcüler ve telemetri Node'da DOM olmadan
  çalışır; testler böyle koşar. Görselleştirme durumu yalnızca okur.
* **Tek motor yolu.** Her motor komutu `ControlArbiter.submit()` üzerinden geçer. Bir test,
  kaynak kodu tarayarak bunu zorunlu kılar.
* **Deterministik zaman.** Simülasyon sabit adımlıdır. Gürültü kaynakları sabit tohumla
  çalışır, yani aynı girdiler hep aynı sonucu verir.
* **Firmware modülleri donanımdan bağımsızdır.** `firmware/*/src/*.h` başlık-dosyası C++11
  modülleridir. Pinlere ve saate yalnızca ince `.ino` sketch'leri dokunur. Bu sayede firmware
  mantığı bilgisayarda host testleriyle test edilebilir.

## 3. Three.js simülasyonu

**Demo videosu:** [`demo.mp4`](../demo.mp4) (86 s, ana klasörde). Depo ağında
tam bir görevi gösterir: alma, taşıma, teslim ve END. Arduino 2 · LCD paneli de görünür.
Videodaki her şey simülasyondur; donanım veya Tinkercad kaydı değildir.

* **Ortam:**
  * depo zemini ve beyaz mat üzerinde siyah bant çizgi;
  * iki sahne: düz **çizgi rotası** ve **depo ağı** (`?scene=network`);
  * ağda dört yollu kavşaklar, T kavşaklar, eğri köşe, iki çıkmaz sokak ve START / PICKUP /
    DELIVERY / END istasyonları vardır.
* **Robot modeli.** Diferansiyel sürüş kinematiği ve L293D + DC motor modeli: PWM, ölü bölge,
  hızlanma sınırları. SG90 servo ve çene mekanizması ile temas modeli.
* **Sensörler:**
  * LDR: yansıma tabanlı ADC okuması, beyaz 920, siyah 90;
  * HC-SR04: yatay ışın yelpazesi ve dikey koni ile ışın izleme; 2 cm kör bölge, 200 cm menzil,
    60 ms ölçüm periyodu.
* **Pano (dashboard):**
  * robot durumu, güvenlik, navigasyon, paketler, otonomi, sensörler, motorlar ve tutucu;
  * parametreler, olay günlüğü ve **Arduino 2 · LCD** paneli (Faz 7).
* **Kontroller:**
  * klavye ile elle sürüş;
  * otonom mod;
  * acil durdurma (Esc) ve normal durdurma (Space);
  * engel yerleştirme, sensör arızası simülasyonu, sahne seçimi;
  * görev başlatma ve parametre ayarı.

## 4. Arduino 1 mimarisi ve sorumlulukları

`firmware/arduino1/`: robotun ana kontrolcüsü.

| Modül | Sorumluluk |
|---|---|
| `RobotController.h` | Kontrol döngüsü (20 ms): algıla → karar ver → güvenlik hakemi → çıkışlar → telemetri |
| `MotorController.h` | L293D yön eşlemesi, PWM sınırları, ölü bölge, hızlanma rampası, yön değişiminde sıfırdan geçiş |
| `LineSensor.h`, `LineFollower.h` | LDR filtreleme ve histerezis; SIMPLE/PID çizgi izleme, çizgi kaybında arama |
| `JunctionDetector.h`, `Route.h`, `RouteNavigator.h`, `Maneuver.h` | Kavşak ve istasyon işareti algılama, yapılandırılmış rota kuyruğuna göre dönüşler |
| `ObstacleSafety.h`, `EmergencyStop.h` | HC-SR04 ile engel durdurma ve devam etme, sensör arızası, mandallı acil durdurma |
| `GripperController.h`, `PackageHandler.h` | Servo rampası; alma ve bırakma adımları, zaman aşımları |
| `MissionManager.h` | 11 durumlu görev durum makinesi (izinli geçiş tablosu) |
| `Telemetry.h` | 128 B halka tampon, `S:`/`E:` için 48 B öncelik payı, `D:`/`H` zamanlaması, `S:` tekrarı |
| `CalibrationStore.h` | LDR kalibrasyonu: EEPROM'da CRC ile saklanır, açılışta yüklenir |
| `StatusIndicator.h` | Durum LED'i ve bloklamayan bip sesleri |

**Pinler:**
* A0/A1: LDR'ler;
* A3: telemetri TX (Arduino 2 D2'ye);
* A4/A5: isteğe bağlı E-stop ve paket anahtarı;
* D2: start düğmesi;
* D3/D11: L293D EN1/EN2 (Timer2 PWM);
* D4–D7: L293D IN1–IN4;
* D8: servo (Timer1);
* D9/D10: LED ve buzzer;
* D12/D13: HC-SR04 TRIG/ECHO.

**İlkeler:**
* `delay()` kullanılmaz; tüm zamanlama `millis()` ile ve taşmaya karşı güvenlidir.
* Dinamik bellek ve `String` yoktur.
* Kalibrasyon olmadan robot başlamaz.
* Eksik donanım dürüstçe raporlanır:
  * A4'te E-stop takılı değilse `E:ESTOP_UNAVAILABLE` gönderilir;
  * paket sensörü yoksa tutma ve bırakma `UNVERIFIED` olarak bildirilir.

## 5. Arduino 2 mimarisi ve LCD telemetrisi

`firmware/arduino2/`: bağımsız ekran birimi. Arduino 1 onu hiç beklemez, Arduino 2 de robotu
hareket ettiremez.

```
D2 SoftwareSerial (63 B) → LineAssembler → FrameParser → TelemetryModel → ekran oluşturucu → LcdShadow → LCD
                                                                ▲
                                          ScreenButton (D4, 30 ms ark önleme)
```

* **Ayrıştırma:**
  * satırlar en fazla 32 karakter olabilir;
  * sözdizimi birebir uymalıdır;
  * adlar Arduino 1'in tablolarından kontrol edilir;
  * değerler aralık kontrolünden geçer (LDR 0–1023, mesafe −2…500);
  * hatalı satırlar reddedilir ve sayılır (`FORM`, `TYPE`, `NAME`, `RNGE`, `LONG`, `BYTE`).
* **Bağlantı:**
  * 1,5 s geçerli çerçeve gelmezse ekranda `NO LINK` yazar;
  * bağlantı gelince kendiliğinden toparlanır;
  * eski sensör değerleri veya eski bir durum asla "canlı" gösterilmez;
  * bir `S:` değişikliği kaçmış olabilirse (bağlantı kaybı, reddedilen satır, tampon taşması,
    `E:TLM_OVERFLOW`) durum "bilinmiyor" sayılır.
* **Beş ekran** (D4 düğmesiyle geçilir):

| Ekran | Satır 1 | Satır 2 |
|---|---|---|
| 1 Main | durum etiketi (`TO PICKUP`, `PKG SECURED`, …) veya `STATE ?` | `LINK OK` / `NO LINK 12s` / `WAIT LINK` |
| 2 Sensors | `L ####  R ####` | `DIST ###cm` / `DIST NO ECHO` / `DIST FAULT` |
| 3 Mission | görev aşaması | ilerleme (`P`, `C`, `D`) ve görevin durduğu yer |
| 4 Events | `!EVENT` (güvenlik olayı) ve yaşı | olay etiketi |
| 5 Diagnostics | bağlantı durumu, son çerçevenin yaşı | hata, taşma sayaçları, son hata kodu |

* **Titreme yok:** ekran 5 Hz'de yenilenir ve yalnızca değişen karakterler yazılır;
  `lcd.clear()` yalnızca `setup()`'ta çağrılır.

## 6. Seri haberleşme protokolü

Tek yönlü bağlantı: Arduino 1 A3 → Arduino 2 D2, SoftwareSerial, 9600 baud, 8N1. Ortak GND
gerekir. ASCII, satır başına bir çerçeve, `\n` ile biter; `\r\n` de kabul edilir.

| Çerçeve | Anlam | Sıklık |
|---|---|---|
| `S:<DURUM>` | Görev durumu (11 addan biri) | Her değişimde, açılışta ve **her 2 s'de** bir |
| `E:<OLAY>` | Olay (38 addan biri, ör. `E:OBSTACLE`, `E:ESTOP`) | Olay anında |
| `D:<sol>,<sağ>,<mesafe>` | Ham LDR değerleri (0–1023) ve mesafe (cm; `-1` yankı yok, `-2` arıza veya geçerli okuma yok) | 250 ms |
| `H` | Kalp atışı | 500 ms |

* **Trafik:** temiz bir görevde ortalama yaklaşık 80 B/s; bu, 960 B/s'lik hattın yaklaşık
  %8'idir.
* **Arduino 1'in gönderme şekli:**
  * döngü geçişi başına 2 bayt gönderir, böylece kontrol döngüsü bloklanmaz;
  * tampon dolarsa önce periyodik çerçeveler düşer;
  * öncelikli bir çerçeve düşerse `E:TLM_OVERFLOW` gönderilir.
* **Bilinen sınır:** sağlama toplamı yoktur. Bir rakamın içindeki tek bit hatası yanlış ama
  aralık içinde bir değer gösterebilir.

## 7. Otonom robot fonksiyonları

* **Çizgi izleme.** İki LDR ile SIMPLE (aç/kapa) veya PID denetim. Çizgi kaybolursa önce
  yaklaşık 300 ms beklenir, sonra arama yapılır. Arama zaman aşımına uğrarsa robot durur ve
  `LINE_FAILED` bildirilir.
* **Kavşak ve işaret algılama:**
  * iki sensör birden siyah görürse bu bir **kavşak çubuğu**dur;
  * siyah ≥ 600 ms sürerse bu bir **istasyon işareti**dir;
  * tek taraflı darbeler ise yan kollardır.
* **Navigasyon:**
  * **Simülasyonda:** grafik tabanlı planlama yapılır (Dijkstra / A*, dönüş maliyetleriyle).
    Engel çıkarsa yeniden planlanır, çıkmaz sokakta U dönüşü yapılır ve odometri ile
    konum belirlenir.
  * **Firmware'de:** enkoder olmadığından yapılandırılmış bir rota karar kuyruğu izlenir; her
    kavşakta sola, sağa veya düz gidilir.
* **Manevralar:** kavşağa yaklaşma, çizgi bulunana kadar yerinde dönüş, zamanlı sürüş.

## 8. Paket alma ve teslim iş akışı

```
IDLE → NAVIGATING_TO_PICKUP → PICKUP_IN_PROGRESS → PACKAGE_SECURED → NAVIGATING_TO_DELIVERY
     → DELIVERY_IN_PROGRESS → DELIVERY_CONFIRMED → NAVIGATING_TO_END → COMPLETED
(aktif herhangi bir durumdan → FAILED veya ABORTED; bitiş durumlarından → IDLE)
```

* **Alma (PICKUP).** Robot istasyona gelir, yavaşça yanaşır (PWM 90), servo çeneleri açar
  (25°) ve kapatır (90°).
  * **Simülasyonda** temas modeli tutuşun başarılı olup olmadığına karar verir.
  * **Firmware'de** paket sensörü yoksa `E:GRIP_UNVERIFIED` gönderilir.
  * Başarısız olursa yeniden denenir; denemeler biterse görev `PICKUP_FAILED` ile başarısız
    olur.
* **Taşıma.** Paket sıkıca tutulur. E-stop veya operatör durdurmasında paket bırakılmaz
  (çeneler açılmaz).
* **Teslim (DELIVERY).** Robot teslim alanında durur ve çeneleri açar. Ardından bırakma
  doğrulanır: firmware'de sensör yoksa `E:RELEASE_UNVERIFIED` gönderilir. Teslimden sonra robot
  END istasyonuna gider.
* **Bekleme.** `PACKAGE_SECURED` ve `DELIVERY_CONFIRMED` durumlarında 500 ms beklenir; bu süre
  simülasyonla firmware'de aynıdır.

## 9. Güvenlik ve engel yönetimi

Öncelik sırası, en yüksekten başlayarak:

1. **Acil durdurma (E-stop).**
   * Mandallıdır: her hareket komutunu engeller.
   * Yalnızca onaylı bir sıfırlamayla bırakılır.
   * Sıfırlama hiçbir şeyi kendiliğinden yeniden başlatmaz.
   * Görev `ABORTED` olur. Firmware burada yalnızca `E:ESTOP` gönderir; simülasyon da Faz 7
     incelemesinden sonra aynı davranır.
2. **Engel güvenliği (HC-SR04).**
   * Engel ≤ 15 cm ise robot durur; ≥ 20 cm ise devam eder.
   * Devam etmek için art arda 3 temiz okuma gerekir.
   * Art arda 2 başarısız okuma sensör arızası (`SENSOR_FAULT`) sayılır ve hareketi engeller.
   * Açılışta, yol temiz doğrulanana kadar (`INITIALIZING`) robot hareket etmez.
3. **Kontrol kaynağı.** Komut yalnızca sahibinden kabul edilir (MANUAL, AUTONOMOUS veya
   ARDUINO). Mod değişirken motorlar önce durur.
4. **Motor kontrolcüsü.** Hızlanma sınırları ve yön değişiminde sıfırdan geçiş.

Simülasyonda ayrıca bir çarpışma kısıtı son savunma hattıdır.

## 10. Faz 1–7 geliştirme geçmişi

| Faz | Kapsam | Birleştirme |
|---|---|---|
| 1 | Vite/Three.js temeli, depo, robot modeli, diferansiyel sürüş, klavye | `d5fa085` (2026-12-05) |
| 2 | Pist geometrisi, sanal LDR'ler, çizgi izleme (SIMPLE/PID), işaret algılama | PR #1 → `67798da` |
| 3 | HC-SR04 ışın izleme, engeller, engel durdurma ve devam, güvenlik hakemi, acil durdurma | PR #2 → `6c32459` |
| 4 | Grafik navigasyon: kavşak kararları, rota planlama, yeniden yönlendirme, çıkmaz sokaklar, görevler | PR #3 → `7e42ec7` |
| 5 | Paketler, tutucu temas modeli, alma / taşıma / teslim, teslim görevi durum makinesi | PR #4 → `a727a6e` |
| — | Simülasyon zamanında deterministik E2E testleri | PR #6 → `339f892` (2026-12-07) |
| 6 | Arduino 1 firmware'i: çizgi izleme, rota kararları, HC-SR04 güvenliği, tutucu, görev FSM, telemetri, EEPROM kalibrasyonu | PR #5 → `ce87039` (2026-12-07) |
| 7 | Arduino 2 LCD telemetri ekranı, Arduino 1 `S:` tekrarı, telemetri zincirinin tarayıcı simülasyonuna entegrasyonu, golden replay | PR #7 |

## 11. Simülasyon ve firmware entegrasyonu

Faz 7 ile iki Arduino arasındaki telemetri zinciri tarayıcı simülasyonunun içinde çalışır
(`src/telemetry/`). Zincir:
1. **`TelemetryBridge`** simüle robotu izler. Arduino 1'in `RobotController`'ının yaptığı
   çağrıları aynı sırayla yapar.
2. **`Arduino1Telemetry`** (`Telemetry.h` port'u) çerçeveleri kuyruğa alır.
3. **`SerialLink`** 9600 baud kabloyu modeller: 63 B alıcı tamponu, taşma, kablo kesme,
   tohumlu bit hatası.
4. **`Arduino2Display`** (Arduino 2 ayrıştırıcısı, modeli, ekranları ve düğmesinin port'u)
   LCD'yi oluşturur.

Panodaki **Arduino 2 · LCD** paneli bu ekranı gösterir. Düğmeleri, hepsi simülasyon
zamanında:
* D4 (sonraki ekran);
* kabloyu kes / bağla;
* gürültü;
* Arduino 2'yi 2 s durdur (alıcı tamponunu taşırmak için).

**Firmware ile tutarlılık nasıl sağlanıyor**
* **Golden replay.** 7 senaryo hem derlenmiş C++ firmware'inden hem de JavaScript port'undan
  geçirilir. İki çıktı da depodaki `*.golden` dosyasına birebir eşit olmalıdır: her LCD
  karesi, yazılan karakter sayısı, sayaçlar ve gönderilen her bayt. Bu, Arduino 1'in
  telemetri kuyruğunu ve Arduino 2'nin alıcı mantığının tamamını kapsar.
* **Parite testi.** Durum ve olay tabloları, LCD etiketleri, zamanlamalar ve 19 ortak
  parametre doğrudan firmware başlık dosyalarından okunup karşılaştırılır.
* **Bilinçli farklar.** Aşağıdaki 6 fark testte sabitlenmiş ve belgelenmiştir:
  * PID kp/kd: 260/12 (simülasyon) ve 160/8 (firmware); hata ölçekleri farklıdır;
  * çizgi arama zaman aşımı: 5000 ve 4000 ms;
  * servo hızı: 150 ve 90 °/s;
  * alma deneme sayısı: 2 ve 1;
  * paket işleme zaman aşımı: 15000 ve 8000 ms.
* **Olay sırası.** Bir kontrol adımındaki olaylar firmware'in sırasıyla gönderilir: güvenlik,
  operatör başlat/durdur, çizgi/rota, paket.

**Önemli ayrım.** Tarayıcıdaki robotu firmware'in C++ kontrol kodu değil, simülatörün kendi
denetleyicileri (Faz 2–5) sürer. Firmware'den port edilen ve onunla karşılaştırılarak
doğrulanan kısım yalnızca telemetri ve ekran yoludur. Görev durumlarının sırası ve olay
türleri aynıdır, ancak örneğin bir alma işleminin süresi robottakinden farklı olabilir.

## 12. Yazılım test sonuçları ve kapsam

Final doğrulama, birleştirme öncesi son commit üzerinde yerelde (macOS) çalıştırıldı. Aynı
zincir CI'da (GitHub Actions, Ubuntu, GCC) da koşar.

| Test | Sonuç |
|---|---|
| Vitest (birim + entegrasyon) | **562 / 562 geçti**, 48 dosya |
| Arduino 1 host testleri (C++11, `-Wall -Wextra -Werror`; derleyici destekliyorsa ASan + UBSan ile) | **110 test, 570 kontrol, 0 hata** |
| Arduino 2 + bağlantı host testleri | **39 test, 196.299 kontrol, 0 hata** |
| Golden replay (C++ firmware ve JS port) | **7 senaryo, 0 uyuşmazlık** |
| Playwright E2E (Chromium) | **30 / 30 geçti** (3'ü Faz 7) |
| Tinkercad bundle kontrolü | güncel |

**Vitest kapsamı:**

| Ölçüt | Oran |
|---|---|
| Satır (statements) | %97,21 |
| Dal (branches) | %92,15 |
| Fonksiyon | %97,64 |
| Satır (lines) | %98,51 |
| `src/telemetry` (satır) | %99,12 |

Hedef %80'di.

**Testlerin güvenilirliği.** E2E testlerindeki bekleme süreleri gerçek saatle değil,
simülasyon zamanıyla ölçülür, bu yüzden yavaş bir çizici sonucu değiştiremez. Önemli
düzeltmeler mutasyon denemesiyle sınandı: düzeltme geri alınınca ilgili testler başarısız
oluyor.

## 13. Firmware bellek kullanımı

ATmega328P (Arduino Uno), avr-gcc 7.3.0 (arduino:avr 1.8.8), depo derlemesi (`-Os -flto`):

| | Flash | Statik SRAM (.data + .bss) | Yığın için kalan | `arduino-cli compile` |
|---|---|---|---|---|
| Arduino 1 | 23.890 / 32.256 B (%74,1) | 985 / 2.048 B (%48,1) | 1.063 B | 23.288 B flash, 966 B RAM |
| Arduino 2 | 11.886 / 32.256 B (%36,8) | 791 / 2.048 B (%38,6) | 1.257 B | 11.274 B flash, 770 B RAM |

İki ikili dosyada da `malloc`, `free` veya `new` yoktur. Ad ve etiket tabloları flash'tadır
(`PROGMEM`).

## 14. Derleme ve build sonuçları

* `npm run firmware:compile`: Tinkercad'e yapıştırılacak iki tek dosyalık sketch de Uno için
  hatasız derlendi.
* `npm run firmware:check`: `firmware/dist/` altındaki bundle'lar kaynakla güncel.
* `npm run build` (Vite): başarılı. Çıktı:
  * `dist/index.html` 2,98 kB;
  * CSS 8,86 kB;
  * JS yaklaşık 816 kB (gzip ile yaklaşık 218 kB).
* **Tekrarlanabilirlik:**
  * araç zinciri `npm run firmware:setup` ile sabitlenmiş sürümlerle kurulur (arduino:avr
    1.8.8, Servo 1.2.2, LiquidCrystal 1.0.7);
  * `npm ci` kilit dosyasına göre kurar;
  * `npm run validate` CI'ın çalıştırdığı her şeyi çalıştırır.

## 15. Bilinen sınırlamalar

**Simülasyon**
* Odometri kusursuzdur (tekerlek kayması yok). Gerçek TT motorlarında enkoder yoktur.
* Tutma modeli deterministik ve düzlemseldir: kaldırma ekseni, devrilme ve sekme yoktur.
* HC-SR04 bir ışın yelpazesiyle modellenir: yansıma, açı kayıpları ve parazit yoktur.
* İş hücresi sınır kilidi yoktur: elle sürülen robot matın dışına çıkabilir.
* Diğer ayrıntılar [`README.en.md`](../README.en.md#known-limitations) → *Known limitations* bölümündedir.

**Firmware**
* Enkoder olmadığından rota, yapılandırılmış bir karar kuyruğudur.
* Paket sensörü yoksa tutma ve bırakma `UNVERIFIED` olarak bildirilir.
* E-stop yalnızca A4'e takılırsa vardır.
* SoftwareSerial TX gönderirken servo hafifçe titreyebilir.
* Arduino 2'de D13 LED'i, LCD D7 ile aynı pini paylaştığı için titrer.

**Simülasyon–firmware entegrasyonu**
* Tarayıcıdaki robot firmware koduyla sürülmez (§ 11).
* Simülatör 15 olay türünü hiç göndermez: kalibrasyon, rota doğrulama, zaman aşımları, grip
  sensörü ve başlatma reddi olayları. Liste `docs/ARDUINO2_TELEMETRY.md` § 9'dadır ve bir
  testle kontrol edilir.
* Firmware bazı hataları iki kez bildirir; simülatör bir kez bildirir.
* Görev dışında sürüşte (elle sürüş, istasyona navigasyon) simüle Arduino 1 `S:IDLE` bildirir
  ve çizgi/rota olayı göndermez. Gerçek robot görev dışında zaten sürmez.
* Kablo gürültüsü basit bir modeldir: bayt başına tek bit hatası.

**Protokol**
* Sağlama toplamı yoktur (§ 6).
* Tinkercad'in zamanlaması gerçek zamandan yavaş olabilir. Gerekirse 1,5 s'lik zaman aşımı
  `RxConfig.h` içinden büyütülebilir.

## 16. Tinkercad doğrulama durumu

**Yapılmadı.** Bu proje boyunca Tinkercad erişimi yoktu. Doğrulanmamış olanlar:
* iki sketch'in Tinkercad'in kendi derleyicisiyle derlenmesi; kod, eski araç zincirine uymak
  için `auto`, `constexpr` ve `nullptr` kullanmaz, ama bu denenmedi;
* devre bağlantıları, LCD, D4 düğmesi ve iki kart arası bağlantı;
* Tinkercad'deki SoftwareSerial zamanlaması.

**Yapılması gerekenler:**
* Arduino 1 için `docs/ARDUINO1_FIRMWARE.md` § 6 (kurulum) ve § 7.1 (LDR kalibrasyonu).
* Arduino 2 için `docs/ARDUINO2_TELEMETRY.md` § 8: elle testler T1–T10. Ana adımlar:
  1. Önce devreyi **çoğaltın** (Duplicate); asıl devreyi değiştirmeyin.
  2. Arduino 2'nin eski kodunu yedekleyin.
  3. D4–GND arasına düğme ekleyin.
  4. `firmware/dist/arduino1_tinkercad/arduino1_tinkercad.ino` ve
     `firmware/dist/arduino2_tinkercad/arduino2_tinkercad.ino` dosyalarını yapıştırın.
  5. Testleri sırayla yapın: açılışta `LINK OK`, ekran geçişleri, sensör değerleri, görev,
     engel olayı, kablo kesme ve `NO LINK`, toparlanma, seri konsol ve tanılama sayaçları.
* Sonuçlar (geçti/kaldı ve Tinkercad derleme çıktısı) kaydedilmelidir.

## 17. Fiziksel donanım doğrulama durumu

**Yapılmadı.** Hiçbir bileşen gerçek donanımda çalıştırılmadı. Gerçek donanımda doğrulanması
gerekenler:
* motor yön eşlemesi ve ölü bölge;
* LDR kalibrasyonu ve bant genişliğine göre sensör aralığı;
* HC-SR04 menzili ve arızaları;
* servo tutma kuvveti ve paket boyutları;
* E-stop kablolaması (A4);
* LCD kontrastı ve bağlantıları;
* D4 düğmesi;
* iki kart arası bağlantı zamanlaması;
* telemetri sırasında servo titremesi;
* güç kaynağı ve gürültü.

Yazılım testleri bu donanım davranışlarının yerine geçmez.

## 18. Sonuç

Proje, planlanan yedi fazı **yazılım düzeyinde** tamamladı:

* Tam etkileşimli bir 3B simülasyon: çizgi izleme, kavşak navigasyonu, engel güvenliği,
  acil durdurma, paket alma/taşıma/teslim. Ayrıca iki Arduino arasındaki telemetri zincirinin
  simülasyon içi bir modeli ve LCD paneli.
* Uno sınırlarına sığan iki firmware:
  * Arduino 1 için %74 flash ve %48 statik SRAM;
  * Arduino 2 için %37 flash ve %39 statik SRAM.
  * İkisi de dinamik bellek kullanmaz ve bloklamaz.
* Geniş bir otomatik test altyapısı:
  * 562 Vitest testi;
  * yaklaşık 197 bin kontrollü 149 C++ host testi;
  * firmware ile JavaScript port'unu karşılaştıran golden replay;
  * 30 E2E testi.

  Hepsi CI'da her değişiklikte çalışır.

Projenin bir sonraki adımı yazılım değil **fiziksel doğrulamadır**: § 16'daki Tinkercad elle
test listesi ve § 17'deki donanım kontrolleri. Bunlar yapılana kadar firmware, "derlenmiş ve
yazılımda test edilmiş ama Tinkercad'de ve donanımda doğrulanmamış" olarak değerlendirilmelidir.
