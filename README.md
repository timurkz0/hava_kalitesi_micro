# Hava Kalitesi İzleme ve Havalandırma Sistemi

**Introduction to Microcomputers — 2026-27 Güz Dönem Projesi**

PIC16F877A tabanlı, PC'den kontrol edilen hava kalitesi izleme ve havalandırma sistemi. Sistem ortamdaki gaz seviyesini (MQ-135) ve sıcaklığı (LM75A) ölçer, verileri 500 ms'de bir PC'ye gönderir. Hava kötüleştikçe fanı hızlandırır, tehlikeli seviyede görsel ve sesli alarm verir. Python arayüzünden canlı grafik izlenir; fan hızı, çalışma modu, alarm eşikleri ve alarm susturma uzaktan kontrol edilir.

- **Mikrodenetleyici:** PIC16F877A @ 20 MHz, saf Assembly (MPLAB X + PIC-AS)
- **PC arayüzü:** Python (pyserial, tkinter, matplotlib)
- **Haberleşme:** Hardware USART, 9600 baud, 8N1, USB-UART modülü üzerinden

---

## Klasör Yapısı

```
hava_kalitesi_micro/
├── interface/                 Python PC arayüzü
│   ├── weather_qu_inter.py
│   └── requirements.txt
├── .gitignore
└── README.md
```

Assembly (MPLAB X) projesi eklendiğinde ayrı bir klasöre konacak.

---

## Arayüzü Çalıştırma

```
cd interface
py -3.12 -m pip install -r requirements.txt
py -3.12 weather_qu_inter.py
```

> Bilgisayarda birden fazla Python varsa düz `pip` / `python` farklı Python'lara gidebilir. Bu yüzden kurulum ve çalıştırmada aynı Python'u (`py -3.12`) kullanın.

**Donanım olmadan test:** Port listesinden **SİMÜLASYON (donanımsız test)** seçilip Bağlan'a basılır. Arayüz, PIC gibi davranan bir sınıfla çalışır: sahte telemetri üretir, komutları uygular ve paketlerin yaklaşık %3'ünü bilerek bozar (hata yönetimini göstermek için).

**Kartla çalıştırma:** USB-UART modülü takılır, listeden ilgili COM portu seçilir (Aygıt Yöneticisi → Bağlantı Noktaları'ndan görülebilir), Bağlan'a basılır.

---

## Haberleşme Protokolü

Paketler **binary ve sabit uzunluktadır**. Checksum, başlık hariç veri byte'larının **XOR**'udur.

### PIC → PC: Telemetri (7 byte, 500 ms'de bir)

| Byte | Alan | Açıklama |
|---|---|---|
| 0 | `0xAA` | Başlık |
| 1 | GAZ_H | ADC sonucunun üst 2 biti (ADRESH, sağa yaslı) |
| 2 | GAZ_L | ADC sonucunun alt 8 biti (ADRESL) |
| 3 | SICAKLIK | İşaretli 8-bit °C (LM75A MSB) |
| 4 | FAN | Fan hızı, **yüzde (0–100)** |
| 5 | DURUM | Bit alanları, aşağıdaki tabloda |
| 6 | CHK | byte1 ⊕ byte2 ⊕ byte3 ⊕ byte4 ⊕ byte5 |

**DURUM byte'ı**

| Bit | Anlamı |
|---|---|
| 0 | Mod: 0 = Otomatik, 1 = Manuel |
| 2–1 | Seviye: 0 = Normal, 1 = Uyarı, 2 = Tehlike, 3 = Isınma |
| 3 | Alarm susturuldu mu (1 = susturuldu) |
| 4 | Mod butonu (RB0): **1 = basılı** |
| 5 | Susturma butonu (RB1): **1 = basılı** |
| 6 | Sıcaklık sensörü cevap vermiyor (I2C hatası): **1 = hata**. Arayüz bu durumda sıcaklık yerine "Sensör yok!" gösterir |
| 7 | Kullanılmıyor (0) |

### PC → PIC: Komut (4 byte)

| Byte | Alan | Açıklama |
|---|---|---|
| 0 | `0x55` | Başlık |
| 1 | KOMUT | Komut kodu |
| 2 | DEGER | Komut değeri |
| 3 | CHK | KOMUT ⊕ DEGER |

| KOMUT | Anlamı | DEGER |
|---|---|---|
| `0x01` | Fan hızı (yalnızca Manuel modda uygulanır) | Yüzde, 0–100 |
| `0x02` | Mod seç | 0 = Otomatik, 1 = Manuel |
| `0x03` | Alarm susturma | 0 = alarm açık, 1 = sustur |
| `0x04` | Uyarı eşiği | Eşik / 4 (PIC tarafında ×4 yapılır) |
| `0x05` | Tehlike eşiği | Eşik / 4 (PIC tarafında ×4 yapılır) |

**Örnek:** Fanı %75'e ayarla → `55 01 4B 4A` (0x01 ⊕ 0x4B = 0x4A)

---

## Assembly Ekibi İçin Kurallar

Arayüz aşağıdaki varsayımlarla yazıldı. PIC kodu bunlara uymazsa ekranda yanlış değer görünür.

1. **Fan değeri yüzde olarak gönderilir ve alınır (0–100).** Fan 25 kHz ve ters lojikle sürüldüğü için (PR2 = 199, CCPR1L = 200 − S), PIC'te tek hesap gerekir:
   `CCPR1L = 200 − 2 × yüzde`
   (Yüzdeyi `RLF` ile 2 katına çıkarıp `SUBLW 200` ile 200'den çıkarmak yeterli.)
2. **Başlangıç eşikleri:** Uyarı = **400**, Tehlike = **700** (10-bit ADC değeri). Arayüz açılışta bu değerleri gösteriyor.
3. **Eşik komutları 4'e bölünmüş gelir.** Gelen DEGER 2 kez sola kaydırılarak (×4) 10-bit eşiğe çevrilir.
4. **DURUM byte'ında buton bitleri butona basılıyken 1 olmalı.** Butonlar aktif düşük okunduğu için (dahili pull-up) PORTB bitinin tersi yazılır.
5. **Checksum hatalı komut paketi sessizce atılır**, PIC hiçbir şey yapmaz.
6. **Telemetri 500 ms'de bir** gönderilir (Timer1 100 ms × 5). Arayüz 2 s boyunca geçerli paket alamazsa "Veri gelmiyor" uyarısı verir.
7. **Fan hızı komutu yalnızca Manuel modda uygulanır.** Otomatik modda fan hızını PIC seviyeye göre kendisi belirler, telemetride de gerçek hızı bildirir.

> Not: Çoğu 4-pin PC fanı %0 PWM'de tamamen durmaz, en düşük hızında dönmeye devam eder. Bu fanın kendi davranışıdır, hata değildir.

---

## Pin Bağlantıları (Özet)

| Pin | Fonksiyon | Bağlantı |
|---|---|---|
| RA0/AN0 (2) | ADC | MQ-135 analog çıkışı |
| RA1/AN1 (3) | ADC | 10 kΩ yedek potansiyometre |
| RC2/CCP1 (17) | PWM | Q1 üzerinden 4-pin fan PWM ucu (25 kHz, ters lojik) |
| RC3/SCL (18), RC4/SDA (23) | I2C | LM75A (adres 0x48) |
| RC6/TX (25), RC7/RX (26) | USART | USB-UART modülü (çapraz bağlantı, 5V TTL) |
| RB0 (33), RB1 (34) | Giriş | Mod ve Susturma butonları (aktif düşük, dahili pull-up) |
| RD0–RD2 (19–21) | Çıkış | Yeşil, sarı, kırmızı LED |
| RD3 (22) | Çıkış | Q2 üzerinden buzzer |

Ayrıntılı devre şeması ve bileşen analizi için devre dokümanına (Rev. 2) bakın.

---

## Ekip İçin Git Kullanımı

Çalışmaya başlamadan önce:
```
git pull
```

Değişiklik yaptıktan sonra (ana klasörde):
```
git add .
git commit -m "ne değiştiğini kısaca yaz"
git push
```
