; =====================================================================
;  HAVA KALİTESİ İZLEME VE HAVALANDIRMA SİSTEMİ - PIC16F877A FIRMWARE
;  Introduction to Microcomputers - 2026-27 Güz Dönem Projesi
;
;  Derleyici : MPLAB XC8 PIC Assembler (pic-as), MPLAB X
;  Saat      : 20 MHz kristal (HS)  ->  komut çevrimi 200 ns (5 MIPS)
;  Donanım   : Devre şeması Rev. 2 (12V 4-pin PWM fan, PN2222A sürücü)
;
;  Kullanılan birimler
;    USART  : PC haberleşmesi, 9600 baud 8N1 (RC6/TX, RC7/RX)
;    MSSP   : I2C master 100 kHz, LM75A sıcaklık sensörü (RC3, RC4)
;    ADC    : MQ-135 gaz sensörü AN0 (veya potansiyometre AN1)
;    CCP1   : 25 kHz PWM, fan hız kontrolü (RC2, ters lojik)
;    Timer1 : 100 ms periyotlu kesme (zamanlama tabanı)
;    GPIO   : RB0/RB1 buton girişi, RD0-RD3 LED ve buzzer çıkışı
;
;  Çalışma mantığı
;    - Kesme servis rutini (ISR) kısa tutulur: Timer1 her 100 ms'de
;      TICK bayrağını kurar; USART alım kesmesi komut paketini toplar.
;    - Asıl iş ana döngüde yapılır: 100 ms'de bir ADC, buton, seviye
;      ve çıkışlar; 500 ms'de bir sıcaklık okuma ve telemetri gönderimi.
;    - Ana döngüde gecikme döngüsü yoktur; telemetri byte'ları da
;      beklemeden (TXIF boşaldıkça) birer birer gönderilir.
;
;  Protokol ayrıntıları için README.md'ye bakın.
; =====================================================================

        PROCESSOR 16F877A
#include <xc.inc>

; ---------------------------------------------------------------------
;  Konfigürasyon bitleri
;  HS osilatör, Watchdog kapalı, Power-up Timer açık, Brown-out açık,
;  LVP kapalı (RB3/PGM boşta olduğu için şart), kod koruması kapalı
; ---------------------------------------------------------------------
        CONFIG  FOSC = HS
        CONFIG  WDTE = OFF
        CONFIG  PWRTE = ON
        CONFIG  BOREN = ON
        CONFIG  LVP = OFF
        CONFIG  CPD = OFF
        CONFIG  WRT = OFF
        CONFIG  DEBUG = OFF
        CONFIG  CP = OFF

; =====================================================================
;  AYARLANABİLİR SABİTLER
; =====================================================================
GAZ_KANAL       EQU 0       ; 0 = AN0 (MQ-135),  1 = AN1 (potansiyometre)
ISINMA_SANIYE   EQU 60      ; Açılıştaki ısınma süresi (1..127 saniye)
                            ; MQ-135 ilk açılışta 1-2 dk yüksek değer verir;
                            ; bu süre kısa tutulursa yanlış alarm olabilir.

VARS_UYARI      EQU 400     ; Başlangıç uyarı eşiği   (10-bit ADC)
VARS_TEHLIKE    EQU 700     ; Başlangıç tehlike eşiği (10-bit ADC)
HISTEREZIS      EQU 20      ; Seviye düşerken uygulanan pay (ADC sayımı)

FAN_NORMAL      EQU 20      ; Otomatik modda seviyeye göre fan hızı (%)
FAN_UYARI       EQU 60
FAN_TEHLIKE     EQU 100
FAN_ISINMA      EQU 0

; =====================================================================
;  SABİT DEĞERLER (donanıma bağlı, değiştirmeyin)
; =====================================================================
; Timer1: 20 MHz / 4 = 5 MHz, prescaler 1:8 -> 625 kHz
;         100 ms = 62500 sayım -> başlangıç değeri 65536 - 62500 = 3036
TMR1_BASLANGIC  EQU 3036    ; 0x0BDC
TELEMETRI_TICK  EQU 5       ; 5 x 100 ms = 500 ms

; ADC: ADCON0 = ADCS1:0=10 (ADCS2=1 ile Fosc/64, TAD = 3.2 us), kanal, ADON
ADCON0_DEGER    EQU 0x81 + (GAZ_KANAL * 8)
; ADCON1 = ADFM=1 (sağa yaslı), ADCS2=1, PCFG=0100 (AN0, AN1, AN3 analog)
ADCON1_DEGER    EQU 0xC4

; LM75A I2C adresi = 0x48 + (A2 A1 A0): A0-A2 GND ise 0x48, hepsi
; VCC'de ise 0x4F. Adres SABİT DEĞİL: açılışta ve okuma her başarısız
; olduğunda 0x48..0x4F denenir, cevap veren adres kullanılır
; (SENSOR_BUL). Böylece modülün A0-A2 bağlantısı ne olursa olsun çalışır.
LM75_ILK_ADRES  EQU 0x48
LM75_SON_ADRES  EQU 0x4F
LM75_SICAKLIK_REG EQU 0x00              ; Sıcaklık kaydının pointer'ı

; Haberleşme
TELEMETRI_BASLIK EQU 0xAA
KOMUT_BASLIK    EQU 0x55
TELEMETRI_BOY   EQU 7

CMD_FAN         EQU 0x01
CMD_MOD         EQU 0x02
CMD_SUSTUR      EQU 0x03
CMD_UYARI_ESIK  EQU 0x04
CMD_TEHLIKE_ESIK EQU 0x05

; Seviye kodları (DURUM byte'ının bit2-bit1 alanı)
SEV_NORMAL      EQU 0
SEV_UYARI       EQU 1
SEV_TEHLIKE     EQU 2
SEV_ISINMA      EQU 3

; PORTD çıkış bitleri
LED_YESIL       EQU 0       ; RD0
LED_SARI        EQU 1       ; RD1
LED_KIRMIZI     EQU 2       ; RD2
BUZZER          EQU 3       ; RD3

; =====================================================================
;  RAM HARİTASI
; =====================================================================
; --- Ortak RAM (0x70-0x7F): her bankadan erişilir -------------------
; ISR'ın kullandığı değişkenler burada durur; böylece kesme hangi
; bankta gelirse gelsin W ve STATUS güvenle saklanabilir.
W_YEDEK         EQU 0x70    ; Context saving: W
STATUS_YEDEK    EQU 0x71    ; Context saving: STATUS
PCLATH_YEDEK    EQU 0x72    ; Context saving: PCLATH
BAYRAK          EQU 0x73    ; ISR -> ana döngü bayrakları
RX_ADIM         EQU 0x74    ; Komut alım durum makinesi adımı (0..3)
RX_BYTE         EQU 0x75    ; Son alınan byte
RX_KOMUT        EQU 0x76    ; Alınmakta olan paketin KOMUT byte'ı
RX_DEGER        EQU 0x77    ; Alınmakta olan paketin DEGER byte'ı
RX_ZAMAN        EQU 0x78    ; Son byte'tan beri geçen tick (zaman aşımı)
KOMUT_KOD       EQU 0x79    ; Doğrulanmış komut (ana döngü işler)
KOMUT_DEGER     EQU 0x7A    ; Doğrulanmış komutun değeri
SISTEM          EQU 0x7B    ; Sistem durum bitleri
I2C_ACK         EQU 0x7C    ; I2C okuma sonunda ACK(0) / NACK(1)
I2C_VERI        EQU 0x7D    ; I2C'den okunan byte
I2C_SAYAC       EQU 0x7E    ; I2C zaman aşımı sayacı

; BAYRAK bitleri
TICK            EQU 0       ; 100 ms doldu
KOMUT_HAZIR     EQU 1       ; Geçerli komut paketi alındı

; SISTEM bitleri
MANUEL          EQU 0       ; 1 = Manuel mod
SUSTURULDU      EQU 1       ; 1 = Alarm susturuldu
YANIP           EQU 2       ; Isınmada sarı LED'in yanıp sönme fazı
I2C_HATA        EQU 3       ; Son I2C işleminde hata oldu

; --- Bank 0 genel amaçlı RAM (0x20-0x6F) ----------------------------
GAZ_H           EQU 0x20    ; Son ADC sonucu (10-bit) üst 2 bit
GAZ_L           EQU 0x21    ;                        alt 8 bit
SICAKLIK        EQU 0x22    ; °C, işaretli 8-bit
FAN_YUZDE       EQU 0x23    ; Fanın şu anki hızı (0-100)
SEVIYE          EQU 0x24    ; 0 Normal, 1 Uyarı, 2 Tehlike, 3 Isınma
YENI_SEVIYE     EQU 0x25
UYARI_H         EQU 0x26    ; Uyarı eşiği (10-bit)
UYARI_L         EQU 0x27
TEHLIKE_H       EQU 0x28    ; Tehlike eşiği (10-bit)
TEHLIKE_L       EQU 0x29
ARG_H           EQU 0x2A    ; Karşılaştırma alt programının argümanı
ARG_L           EQU 0x2B
TICK_SAYAC      EQU 0x2C    ; 0..4 (500 ms sayacı)
ISINMA_SAYAC    EQU 0x2D    ; Kalan ısınma süresi (500 ms birimi)
BUTON_SIMDI     EQU 0x2E    ; bit0 Mod, bit1 Sustur (1 = basılı)
BUTON_ONCEKI    EQU 0x2F    ; Bir önceki örnek
BUTON_YENI      EQU 0x30    ; Bu örnekte yeni basılan butonlar
GECICI          EQU 0x31    ; Genel geçici değişken
DURUM_BYTE      EQU 0x32    ; Telemetri DURUM byte'ı hazırlanırken
CHK             EQU 0x33    ; Telemetri checksum hesabı
SIC_HAM         EQU 0x34    ; LM75A'dan okunan üst byte (MSB)
TX_KALAN        EQU 0x35    ; Gönderilecek kalan byte sayısı
TX_ISARETCI     EQU 0x36    ; Sıradaki byte'ın adresi (FSR ile)
SIC_HAM_L       EQU 0x37    ; LM75A'dan okunan alt byte (LSB)
LM75_ADR        EQU 0x38    ; Bulunan LM75A adresi (7-bit, 0x48..0x4F)
TX_TAMPON       EQU 0x40    ; 0x40-0x46: 7 byte'lık telemetri paketi

; =====================================================================
;  PROGRAM KODU
;  Tüm kod 2K'lık 0. sayfaya sığar; bu yüzden CALL/GOTO için PCLATH
;  ayarı gerekmez (PCLATH hep 0 tutulur).
; =====================================================================
        PSECT   kod, abs, class=CODE, delta=2

; ---------------------------------------------------------------------
;  Reset vektörü (0x0000)
; ---------------------------------------------------------------------
        ORG     0x0000
RESET_VEKTORU:
        goto    BASLA

; ---------------------------------------------------------------------
;  KESME SERVİS RUTİNİ (0x0004)
; ---------------------------------------------------------------------
        ORG     0x0004
KESME:
        ; --- Context saving ---
        ; W hangi bankta olursak olalım ortak RAM'e yazılabilir.
        ; STATUS, SWAPF ile okunur çünkü SWAPF bayrakları bozmaz.
        movwf   W_YEDEK
        swapf   STATUS, W
        clrf    STATUS              ; Bank 0'a geç (RP0=RP1=IRP=0)
        movwf   STATUS_YEDEK
        movf    PCLATH, W
        movwf   PCLATH_YEDEK
        clrf    PCLATH

        ; --- Timer1: 100 ms doldu mu? ---
        btfss   TMR1IF
        goto    KESME_RX
        bcf     TMR1ON              ; Yeniden yüklerken sayaç dursun
        movlw   high(TMR1_BASLANGIC)
        movwf   TMR1H
        movlw   low(TMR1_BASLANGIC)
        movwf   TMR1L
        bsf     TMR1ON
        bcf     TMR1IF
        bsf     BAYRAK, TICK        ; Ana döngüye haber ver

        ; Yarım kalmış komut paketi için zaman aşımı: 2 tick (100-200 ms)
        ; boyunca yeni byte gelmezse durum makinesi başa döner.
        incf    RX_ZAMAN, F
        movlw   2
        subwf   RX_ZAMAN, W         ; C = 1 ise RX_ZAMAN >= 2
        btfsc   CARRY
        clrf    RX_ADIM

KESME_RX:
        ; --- USART: byte geldi mi? ---
        btfss   RCIF
        goto    KESME_CIKIS

        btfss   OERR                ; Taşma hatası (overrun) var mı?
        goto    RX_FERR_KONTROL
        bcf     CREN                ; OERR yalnızca CREN kapatılıp
        bsf     CREN                ; açılarak temizlenir
        movf    RCREG, W            ; FIFO'da kalanları at
        movf    RCREG, W
        clrf    RX_ADIM
        goto    KESME_CIKIS

RX_FERR_KONTROL:
        btfss   FERR                ; Çerçeve hatası (framing) var mı?
        goto    RX_OKU
        movf    RCREG, W            ; Hatalı byte'ı okuyup at
        clrf    RX_ADIM
        goto    KESME_CIKIS

RX_OKU:
        movf    RCREG, W            ; Okumak RCIF'i temizler
        movwf   RX_BYTE
        clrf    RX_ZAMAN

        ; Paket durum makinesi: [0x55] [KOMUT] [DEGER] [CHK]
        movf    RX_ADIM, W
        btfsc   ZERO
        goto    RX_ADIM0
        xorlw   1
        btfsc   ZERO
        goto    RX_ADIM1
        movf    RX_ADIM, W
        xorlw   2
        btfsc   ZERO
        goto    RX_ADIM2

        ; Adım 3: checksum kontrolü (KOMUT ^ DEGER ^ CHK == 0 olmalı)
        clrf    RX_ADIM
        movf    RX_KOMUT, W
        xorwf   RX_DEGER, W
        xorwf   RX_BYTE, W
        btfss   ZERO
        goto    KESME_CIKIS         ; Hatalı paket: sessizce atılır
        btfsc   BAYRAK, KOMUT_HAZIR
        goto    KESME_CIKIS         ; Önceki komut henüz işlenmedi
        movf    RX_KOMUT, W
        movwf   KOMUT_KOD
        movf    RX_DEGER, W
        movwf   KOMUT_DEGER
        bsf     BAYRAK, KOMUT_HAZIR ; İşleme ana döngüde yapılır
        goto    KESME_CIKIS

RX_ADIM0:                           ; Başlık (0x55) bekleniyor
        movf    RX_BYTE, W
        xorlw   KOMUT_BASLIK
        btfsc   ZERO
        incf    RX_ADIM, F
        goto    KESME_CIKIS

RX_ADIM1:                           ; KOMUT byte'ı
        movf    RX_BYTE, W
        movwf   RX_KOMUT
        incf    RX_ADIM, F
        goto    KESME_CIKIS

RX_ADIM2:                           ; DEGER byte'ı
        movf    RX_BYTE, W
        movwf   RX_DEGER
        incf    RX_ADIM, F

KESME_CIKIS:
        ; --- Context geri yükleme (ters sırayla) ---
        movf    PCLATH_YEDEK, W
        movwf   PCLATH
        swapf   STATUS_YEDEK, W
        movwf   STATUS              ; Eski bank ve bayraklar geri gelir
        swapf   W_YEDEK, F          ; SWAPF ile W'yi STATUS'u bozmadan
        swapf   W_YEDEK, W          ; geri yükle
        retfie

; =====================================================================
;  BAŞLANGIÇ AYARLARI
; =====================================================================
BASLA:
        ; --- RAM'i temizle (0x20-0x7F, ortak RAM dahil) ---
        bcf     STATUS, 7           ; IRP=0: Dolaylı adresleme bank 0/1
        movlw   0x20
        movwf   FSR
RAM_TEMIZLE:
        clrf    INDF
        incf    FSR, F
        btfss   FSR, 7              ; FSR 0x80 olunca dur
        goto    RAM_TEMIZLE

        ; --- Port çıkışlarını sıfırla (TRIS'ten önce) ---
        BANKSEL PORTA
        clrf    PORTC
        clrf    PORTD

        ; --- Bank 1 kayıtçıları ---
        BANKSEL TRISA
        movlw   0xFF
        movwf   BANKMASK(TRISA)     ; RA0/AN0, RA1/AN1 analog giriş
        movwf   BANKMASK(TRISB)     ; RB0, RB1 buton (RB6/RB7 ICSP)
        movlw   0xD8                ; 1101 1000: RC7 RX, RC6 TX, RC4 SDA,
        movwf   BANKMASK(TRISC)     ; RC3 SCL giriş; RC2 PWM çıkış
        clrf    BANKMASK(TRISD)     ; RD0-RD3 LED/buzzer çıkış

        movlw   0x7F                ; RBPU=0: PORTB dahili pull-up açık
        movwf   BANKMASK(OPTION_REG)
        movlw   0x07                ; Komparatörler kapalı
        movwf   BANKMASK(CMCON)
        movlw   ADCON1_DEGER        ; Sağa yaslı, Fosc/64, AN0/AN1 analog
        movwf   BANKMASK(ADCON1)

        movlw   199                 ; PWM periyodu: (199+1) x 4 x 50 ns
        movwf   BANKMASK(PR2)       ; = 40 us -> 25 kHz

        movlw   129                 ; 20 MHz / (16 x (129+1)) = 9615 baud
        movwf   BANKMASK(SPBRG)
        movlw   0x24                ; TXEN=1, BRGH=1, asenkron
        movwf   BANKMASK(TXSTA)

        movlw   0x80                ; SMP=1: 100 kHz için slew kontrolü kapalı
        movwf   BANKMASK(SSPSTAT)
        movlw   49                  ; 20 MHz / (4 x (49+1)) = 100 kHz
        movwf   BANKMASK(SSPADD)
        clrf    BANKMASK(SSPCON2)

        clrf    BANKMASK(PIE1)      ; Kesmeler en son açılacak

        ; --- Bank 0 kayıtçıları ---
        BANKSEL PORTA

        ; ADC: kanal seçili, modül açık
        movlw   ADCON0_DEGER
        movwf   ADCON0

        ; PWM: fan başlangıçta %0 (CCPR1L = 200 - 2 x 0 = 200)
        movlw   200
        movwf   CCPR1L
        movlw   0x0C                ; CCP1 PWM modu, DC1B1:0 = 00
        movwf   CCP1CON
        movlw   0x04                ; Timer2 açık, prescaler 1:1
        movwf   T2CON

        ; USART: seri port açık, sürekli alım
        movlw   0x90                ; SPEN=1, CREN=1
        movwf   RCSTA

        ; MSSP: I2C master
        movlw   0x28                ; SSPEN=1, SSPM=1000 (I2C master)
        movwf   SSPCON

        ; Değişkenlerin başlangıç değerleri
        movlw   high(VARS_UYARI)
        movwf   UYARI_H
        movlw   low(VARS_UYARI)
        movwf   UYARI_L
        movlw   high(VARS_TEHLIKE)
        movwf   TEHLIKE_H
        movlw   low(VARS_TEHLIKE)
        movwf   TEHLIKE_L
        movlw   ISINMA_SANIYE * 2   ; 500 ms birimine çevir
        movwf   ISINMA_SAYAC
        movlw   SEV_ISINMA
        movwf   SEVIYE

        ; LM75A'nın adresini bul (0x48..0x4F)
        call    SENSOR_BUL

        ; Timer1: prescaler 1:8, dahili saat, 100 ms
        movlw   high(TMR1_BASLANGIC)
        movwf   TMR1H
        movlw   low(TMR1_BASLANGIC)
        movwf   TMR1L
        movlw   0x31                ; T1CKPS=11 (1:8), TMR1ON=1
        movwf   T1CON

        ; Kesmeler: Timer1 taşma + USART alım
        clrf    PIR1
        BANKSEL PIE1
        movlw   0x21                ; RCIE=1, TMR1IE=1
        movwf   BANKMASK(PIE1)
        BANKSEL PORTA
        movlw   0xC0                ; GIE=1, PEIE=1
        movwf   INTCON

; =====================================================================
;  ANA DÖNGÜ
;  Burada hiç bekleme yapılmaz; her tur sadece bayraklara bakar.
;  Döngüdeki tüm alt programlar Bank 0'da girip Bank 0'da döner.
; =====================================================================
ANA_DONGU:
        btfsc   BAYRAK, TICK        ; 100 ms geçti mi?
        call    TICK_ISLE
        btfsc   BAYRAK, KOMUT_HAZIR ; PC'den komut geldi mi?
        call    KOMUT_ISLE
        call    TX_SURDUR           ; Bekleyen telemetri byte'ı varsa gönder
        goto    ANA_DONGU

; ---------------------------------------------------------------------
;  TICK_ISLE: her 100 ms'de bir çalışır
; ---------------------------------------------------------------------
TICK_ISLE:
        bcf     BAYRAK, TICK
        call    ADC_OKU             ; Gaz seviyesini ölç
        call    BUTON_OKU           ; Butonları örnekle (100 ms = debounce)
        call    SEVIYE_HESAPLA      ; Normal / Uyarı / Tehlike / Isınma
        call    CIKIS_GUNCELLE      ; LED, buzzer, fan

        incf    TICK_SAYAC, F       ; 5 tick = 500 ms oldu mu?
        movf    TICK_SAYAC, W
        xorlw   TELEMETRI_TICK
        btfss   ZERO
        return
        clrf    TICK_SAYAC

        ; --- 500 ms'de bir yapılan işler ---
        movlw   1 << YANIP          ; Isınma LED'i için yanıp sönme fazı
        xorwf   SISTEM, F
        movf    ISINMA_SAYAC, F     ; Isınma süresini azalt (0'da kalır)
        btfss   ZERO
        decf    ISINMA_SAYAC, F
        call    SICAKLIK_OKU        ; Sıcaklığı oku (I2C)
        call    TELEMETRI_HAZIRLA   ; 7 byte'lık paketi tampona koy
        return

; ---------------------------------------------------------------------
;  ADC_OKU: seçili kanalı ölçer -> GAZ_H:GAZ_L (0-1023)
;  Kanal hiç değişmediği ve ölçümler 100 ms arayla yapıldığı için
;  örnekleme kondansatörü hep doludur; ayrıca bekleme gerekmez.
;  Dönüşüm ~12 TAD = 38 us sürer.
; ---------------------------------------------------------------------
ADC_OKU:
        bsf     GO_nDONE            ; Dönüşümü başlat
ADC_BEKLE:
        btfsc   GO_nDONE            ; Bitince donanım GO'yu sıfırlar
        goto    ADC_BEKLE
        movf    ADRESH, W           ; Üst 2 bit (Bank 0)
        movwf   GAZ_H
        BANKSEL ADRESL
        movf    BANKMASK(ADRESL), W ; Alt 8 bit (Bank 1)
        BANKSEL PORTA
        movwf   GAZ_L
        return

; ---------------------------------------------------------------------
;  BUTON_OKU: RB0 (Mod) ve RB1 (Sustur)
;  Butonlar aktif düşük: basılıyken pin 0 okunur, bu yüzden tersi alınır.
;  Sadece "yeni basılma" anında (önceki örnekte basılı değilken) işlem
;  yapılır; basılı tutmak tekrar tekrar tetiklemez.
; ---------------------------------------------------------------------
BUTON_OKU:
        comf    PORTB, W            ; Basılı = 1
        andlw   0x03
        movwf   BUTON_SIMDI

        comf    BUTON_ONCEKI, W     ; YENI = SIMDI AND (NOT ONCEKI)
        andwf   BUTON_SIMDI, W
        movwf   BUTON_YENI
        movf    BUTON_SIMDI, W
        movwf   BUTON_ONCEKI

        btfss   BUTON_YENI, 0       ; Mod butonu: Oto <-> Manuel
        goto    BTN_SUSTUR
        movlw   1 << MANUEL
        xorwf   SISTEM, F
BTN_SUSTUR:
        btfss   BUTON_YENI, 1       ; Susturma butonu: sustur <-> aç
        return
        movlw   1 << SUSTURULDU
        xorwf   SISTEM, F
        return

; ---------------------------------------------------------------------
;  GAZ_ESIK_KARSILASTIR: 16-bit karşılaştırma
;  Çıkış: C = 1 ise GAZ >= ARG,  C = 0 ise GAZ < ARG
;  (GAZ - ARG çıkarması yapılır; borç yoksa C = 1 olur)
; ---------------------------------------------------------------------
GAZ_ESIK_KARSILASTIR:
        movf    ARG_L, W
        subwf   GAZ_L, W            ; Alt byte: borç varsa C = 0
        movf    ARG_H, W
        btfss   CARRY
        incf    ARG_H, W            ; Borcu üst byte'a ekle
        subwf   GAZ_H, W            ; Üst byte: sonuç C'de
        return

; ---------------------------------------------------------------------
;  SEVIYE_HESAPLA
;  - Isınma bitmediyse seviye = ISINMA
;  - Aksi halde gaz değeri eşiklerle karşılaştırılır.
;  - Histerezis: üst seviyeye eşikte geçilir; alt seviyeye ancak gaz
;    (eşik - HISTEREZIS) değerinin altına düşünce dönülür. Böylece eşik
;    sınırındaki gürültü LED ve fanı titretmez.
;  - Seviye TEHLİKE'den aşağı inince alarm susturması kendiliğinden
;    kalkar; bir sonraki tehlikede alarm yeniden çalar.
; ---------------------------------------------------------------------
SEVIYE_HESAPLA:
        movf    ISINMA_SAYAC, F
        btfsc   ZERO
        goto    SEV_OLC
        movlw   SEV_ISINMA
        movwf   SEVIYE
        return

SEV_OLC:
        ; 1) Ham seviye (histerezissiz)
        movf    TEHLIKE_H, W
        movwf   ARG_H
        movf    TEHLIKE_L, W
        movwf   ARG_L
        call    GAZ_ESIK_KARSILASTIR
        movlw   SEV_TEHLIKE         ; (MOVLW bayrakları değiştirmez)
        btfsc   CARRY
        goto    SEV_HAM_TAMAM
        movf    UYARI_H, W
        movwf   ARG_H
        movf    UYARI_L, W
        movwf   ARG_L
        call    GAZ_ESIK_KARSILASTIR
        movlw   SEV_UYARI
        btfss   CARRY
        movlw   SEV_NORMAL
SEV_HAM_TAMAM:
        movwf   YENI_SEVIYE

        ; 2) Histerezis: yalnızca seviye düşüyorsa uygulanır
        movf    SEVIYE, W
        xorlw   SEV_ISINMA
        btfsc   ZERO
        goto    SEV_YAZ             ; Isınmadan yeni çıkıldı
        movf    SEVIYE, W
        subwf   YENI_SEVIYE, W      ; C = 1 ise YENI >= ESKI
        btfsc   CARRY
        goto    SEV_YAZ             ; Yükseliyor veya aynı: doğrudan geç

        ; Düşüyor: eski seviyenin eşiği seçilir (Tehlike ya da Uyarı)
        movf    UYARI_H, W
        movwf   ARG_H
        movf    UYARI_L, W
        movwf   ARG_L
        movf    SEVIYE, W
        xorlw   SEV_TEHLIKE
        btfss   ZERO
        goto    SEV_HIST
        movf    TEHLIKE_H, W
        movwf   ARG_H
        movf    TEHLIKE_L, W
        movwf   ARG_L
SEV_HIST:
        movlw   HISTEREZIS          ; ARG = eşik - HISTEREZIS
        subwf   ARG_L, F
        btfss   CARRY
        decf    ARG_H, F
        btfss   ARG_H, 7            ; Negatife düştüyse 0'da tut
        goto    SEV_HIST_KARS
        clrf    ARG_H
        clrf    ARG_L
SEV_HIST_KARS:
        call    GAZ_ESIK_KARSILASTIR
        btfss   CARRY
        goto    SEV_YAZ             ; Gaz bandın altına indi: seviye düşer
        movf    SEVIYE, W           ; Hâlâ bant içinde: eski seviye kalır
        movwf   YENI_SEVIYE

SEV_YAZ:
        ; 3) Tehlikeden çıkılıyorsa susturmayı kaldır
        movf    SEVIYE, W
        xorlw   SEV_TEHLIKE
        btfss   ZERO
        goto    SEV_KAYDET
        movf    YENI_SEVIYE, W
        xorlw   SEV_TEHLIKE
        btfss   ZERO
        bcf     SISTEM, SUSTURULDU
SEV_KAYDET:
        movf    YENI_SEVIYE, W
        movwf   SEVIYE
        return

; ---------------------------------------------------------------------
;  CIKIS_GUNCELLE: LED'ler, buzzer ve (Otomatik modda) fan
;  PORTD tek seferde yazılır (bit bit yazmanın read-modify-write
;  sorunlarından kaçınmak için).
; ---------------------------------------------------------------------
CIKIS_GUNCELLE:
        clrf    GECICI

        movf    SEVIYE, W
        btfsc   ZERO
        bsf     GECICI, LED_YESIL   ; Normal -> yeşil
        xorlw   SEV_UYARI
        btfsc   ZERO
        bsf     GECICI, LED_SARI    ; Uyarı -> sarı

        movf    SEVIYE, W
        xorlw   SEV_TEHLIKE
        btfss   ZERO
        goto    CIK_ISINMA
        bsf     GECICI, LED_KIRMIZI ; Tehlike -> kırmızı
        btfss   SISTEM, SUSTURULDU
        bsf     GECICI, BUZZER      ; Susturulmadıysa buzzer
CIK_ISINMA:
        movf    SEVIYE, W
        xorlw   SEV_ISINMA
        btfss   ZERO
        goto    CIK_PORT
        btfsc   SISTEM, YANIP       ; Isınma -> sarı yanıp söner
        bsf     GECICI, LED_SARI
CIK_PORT:
        movf    GECICI, W
        movwf   PORTD

        ; Fan: Manuel modda PC'nin verdiği hız korunur
        btfsc   SISTEM, MANUEL
        return
        movlw   FAN_NORMAL
        movwf   GECICI
        movf    SEVIYE, W
        xorlw   SEV_UYARI
        movlw   FAN_UYARI
        btfsc   ZERO
        movwf   GECICI
        movf    SEVIYE, W
        xorlw   SEV_TEHLIKE
        movlw   FAN_TEHLIKE
        btfsc   ZERO
        movwf   GECICI
        movf    SEVIYE, W
        xorlw   SEV_ISINMA
        movlw   FAN_ISINMA
        btfsc   ZERO
        movwf   GECICI
        movf    GECICI, W
        goto    FAN_AYARLA          ; (FAN_AYARLA'nın RETURN'ü döner)

; ---------------------------------------------------------------------
;  FAN_AYARLA: W = hız yüzdesi (0-100; 100'den büyükse 100 alınır)
;  Fan, Q1 (PN2222A) üzerinden ters lojikle sürülür: PIC çıkışı 1 iken
;  transistör iletimde, fanın PWM ucu 0'dadır. Periyot 200 x 4 sayım
;  olduğundan:  CCPR1L = 200 - 2 x yüzde
;     %0   -> CCPR1L = 200 (çıkış hep 1, fan en düşük hız)
;     %100 -> CCPR1L = 0   (çıkış hep 0, fan tam hız)
; ---------------------------------------------------------------------
FAN_AYARLA:
        movwf   FAN_YUZDE
        sublw   100                 ; 100 - yüzde: borç varsa yüzde > 100
        btfsc   CARRY
        goto    FAN_HESAP
        movlw   100
        movwf   FAN_YUZDE
FAN_HESAP:
        bcf     CARRY
        rlf     FAN_YUZDE, W        ; W = 2 x yüzde
        sublw   200                 ; W = 200 - 2 x yüzde
        movwf   CCPR1L
        return

; ---------------------------------------------------------------------
;  KOMUT_ISLE: ISR'ın doğruladığı komutu uygular
; ---------------------------------------------------------------------
KOMUT_ISLE:
        movf    KOMUT_KOD, W
        xorlw   CMD_FAN
        btfsc   ZERO
        goto    KMT_FAN
        movf    KOMUT_KOD, W
        xorlw   CMD_MOD
        btfsc   ZERO
        goto    KMT_MOD
        movf    KOMUT_KOD, W
        xorlw   CMD_SUSTUR
        btfsc   ZERO
        goto    KMT_SUSTUR
        movf    KOMUT_KOD, W
        xorlw   CMD_UYARI_ESIK
        btfsc   ZERO
        goto    KMT_UYARI
        movf    KOMUT_KOD, W
        xorlw   CMD_TEHLIKE_ESIK
        btfsc   ZERO
        goto    KMT_TEHLIKE
        goto    KMT_BITTI           ; Bilinmeyen komut: yok sayılır

KMT_FAN:                            ; Fan hızı: yalnızca Manuel modda
        btfss   SISTEM, MANUEL
        goto    KMT_BITTI
        movf    KOMUT_DEGER, W
        call    FAN_AYARLA
        goto    KMT_BITTI

KMT_MOD:                            ; 0 = Otomatik, 1 = Manuel
        bcf     SISTEM, MANUEL
        movf    KOMUT_DEGER, F
        btfss   ZERO
        bsf     SISTEM, MANUEL
        goto    KMT_BITTI

KMT_SUSTUR:                         ; 0 = alarm açık, 1 = sustur
        bcf     SISTEM, SUSTURULDU
        movf    KOMUT_DEGER, F
        btfss   ZERO
        bsf     SISTEM, SUSTURULDU
        goto    KMT_BITTI

KMT_UYARI:                          ; Eşik = DEGER x 4 (2 kez sola kaydır)
        movf    KOMUT_DEGER, W
        movwf   UYARI_L
        clrf    UYARI_H
        bcf     CARRY
        rlf     UYARI_L, F
        rlf     UYARI_H, F
        bcf     CARRY
        rlf     UYARI_L, F
        rlf     UYARI_H, F
        goto    KMT_BITTI

KMT_TEHLIKE:
        movf    KOMUT_DEGER, W
        movwf   TEHLIKE_L
        clrf    TEHLIKE_H
        bcf     CARRY
        rlf     TEHLIKE_L, F
        rlf     TEHLIKE_H, F
        bcf     CARRY
        rlf     TEHLIKE_L, F
        rlf     TEHLIKE_H, F

KMT_BITTI:
        bcf     BAYRAK, KOMUT_HAZIR ; ISR yeni komut kabul edebilir
        return

; ---------------------------------------------------------------------
;  TELEMETRI_HAZIRLA: [AA][GAZ_H][GAZ_L][SICAKLIK][FAN][DURUM][CHK]
;  DURUM: bit0 mod, bit2-1 seviye, bit3 susturuldu,
;         bit4 mod butonu basılı, bit5 susturma butonu basılı,
;         bit6 sıcaklık sensörü cevap vermiyor (I2C hatası)
;  CHK  : byte1 ^ byte2 ^ byte3 ^ byte4 ^ byte5
; ---------------------------------------------------------------------
TELEMETRI_HAZIRLA:
        ; DURUM byte'ını oluştur
        movf    SEVIYE, W
        addwf   SEVIYE, W           ; seviye << 1
        movwf   DURUM_BYTE
        btfsc   SISTEM, MANUEL
        bsf     DURUM_BYTE, 0
        btfsc   SISTEM, SUSTURULDU
        bsf     DURUM_BYTE, 3
        btfsc   BUTON_SIMDI, 0
        bsf     DURUM_BYTE, 4
        btfsc   BUTON_SIMDI, 1
        bsf     DURUM_BYTE, 5
        btfsc   SISTEM, I2C_HATA    ; Sıcaklık sensörü cevap vermiyorsa
        bsf     DURUM_BYTE, 6       ; PC'ye bildir (bit6 = 1)

        ; Paketi tampona yaz, checksum'ı aynı anda hesapla
        movlw   TELEMETRI_BASLIK
        movwf   TX_TAMPON
        movf    GAZ_H, W
        movwf   TX_TAMPON + 1
        movwf   CHK
        movf    GAZ_L, W
        movwf   TX_TAMPON + 2
        xorwf   CHK, F
        movf    SICAKLIK, W
        movwf   TX_TAMPON + 3
        xorwf   CHK, F
        movf    FAN_YUZDE, W
        movwf   TX_TAMPON + 4
        xorwf   CHK, F
        movf    DURUM_BYTE, W
        movwf   TX_TAMPON + 5
        xorwf   CHK, F
        movf    CHK, W
        movwf   TX_TAMPON + 6

        movlw   TX_TAMPON           ; Gönderimi başlat
        movwf   TX_ISARETCI
        movlw   TELEMETRI_BOY
        movwf   TX_KALAN
        return

; ---------------------------------------------------------------------
;  TX_SURDUR: USART verici boşsa (TXIF = 1) tampondaki sıradaki
;  byte'ı gönderir. Ana döngüyü hiç bekletmez; 7 byte yaklaşık 7 ms'de
;  ana döngü dönerken arka arkaya gider.
; ---------------------------------------------------------------------
TX_SURDUR:
        movf    TX_KALAN, F
        btfsc   ZERO
        return                      ; Gönderilecek byte yok
        btfss   TXIF
        return                      ; Verici meşgul
        movf    TX_ISARETCI, W
        movwf   FSR                 ; Dolaylı adresleme ile tampondan oku
        movf    INDF, W
        movwf   TXREG
        incf    TX_ISARETCI, F
        decf    TX_KALAN, F
        return

; =====================================================================
;  LM75A SICAKLIK SENSÖRÜ (I2C)
;
;  Sıcaklık kaydı (pointer 0x00) 16 bittir, 11 bit anlamlıdır:
;     Üst byte: [İŞARET][ 2^6  2^5  2^4  2^3  2^2  2^1  2^0 ]
;     Alt byte: [2^-1 2^-2 2^-3][ 0  0  0  0  0 ]   (0.125 °C adım)
;  Üst byte zaten ikiye tümleyen, işaretli 8-bit tam sayı °C'dir;
;  dönüşüm gerekmez (-55..+125 °C sığar). Kesir kısmı atılır.
;  Örnek: 25.125 °C -> 0x19 0x20 -> 0x19 = 25
;         -5 °C     -> 0xFB 0x00 -> 0xFB = -5
; =====================================================================
; SENSOR_BUL: 0x48..0x4F adreslerini sırayla dener, ACK veren ilk adresi
; LM75_ADR'ye yazar. Bulursa I2C_HATA = 0, bulamazsa I2C_HATA = 1
; (LM75_ADR = 0x48 kalır). Açılışta ve her başarısız okumadan sonra
; çağrılır: sensör sonradan takılsa da bulunur.
SENSOR_BUL:
        movlw   LM75_ILK_ADRES
        movwf   LM75_ADR
SB_DONGU:
        bcf     SISTEM, I2C_HATA
        call    I2C_BASLAT
        bcf     CARRY
        rlf     LM75_ADR, W         ; adres << 1 | 0 (yazma)
        call    I2C_YAZ
        call    I2C_BITIR
        btfss   SISTEM, I2C_HATA
        return                      ; Bulundu
        incf    LM75_ADR, F
        movf    LM75_ADR, W
        xorlw   LM75_SON_ADRES + 1
        btfss   ZERO
        goto    SB_DONGU
        movlw   LM75_ILK_ADRES      ; Hiçbiri cevap vermedi
        movwf   LM75_ADR
        return                      ; I2C_HATA = 1 kalır

; SICAKLIK_OKU: Her okumada önce pointer 0x00 yazılır, sonra Repeated
; START ile 2 byte okunur:
;   S [adr+W] [0x00] Sr [adr+R] [MSB] ACK [LSB] NACK P
; Önceki okuma başarısızsa önce adres yeniden aranır. Hata olursa eski
; sıcaklık değeri korunur ve program kilitlenmez.
SICAKLIK_OKU:
        btfsc   SISTEM, I2C_HATA    ; Önceki okuma başarısız mıydı?
        call    SENSOR_BUL
        btfsc   SISTEM, I2C_HATA    ; Sensör hâlâ yoksa eski değer kalsın
        return
        call    I2C_BASLAT
        bcf     CARRY
        rlf     LM75_ADR, W         ; Yazma adresi
        call    I2C_YAZ
        movlw   LM75_SICAKLIK_REG   ; Pointer = 0x00 (sıcaklık)
        call    I2C_YAZ
        call    I2C_TEKRAR_BASLAT   ; Repeated START
        bsf     CARRY
        rlf     LM75_ADR, W         ; Okuma adresi (adres << 1 | 1)
        call    I2C_YAZ
        call    I2C_OKU_ACK         ; Üst byte (MSB = °C)
        movwf   SIC_HAM
        call    I2C_OKU_NACK        ; Alt byte (kesir, kullanılmıyor)
        movwf   SIC_HAM_L
        call    I2C_BITIR
        btfsc   SISTEM, I2C_HATA
        return
        movf    SIC_HAM, W          ; MSB = işaretli tam sayı °C
        movwf   SICAKLIK
        return

; =====================================================================
;  MSSP I2C ALT PROGRAMLARI
;  Hepsi Bank 0'da girer, Bank 0'da döner. Bir adımda hata olursa
;  SISTEM.I2C_HATA kurulur ve sonraki adımlar atlanır (STOP hariç).
; =====================================================================
; I2C_BEKLE: SSPIF'i zaman aşımıyla bekler (256 x 6 çevrim ~ 300 us;
; 100 kHz'de bir byte ~90 us sürer).
I2C_BEKLE:
        clrf    I2C_SAYAC
IB_DONGU:
        btfsc   SSPIF
        goto    IB_TAMAM
        nop
        nop
        decfsz  I2C_SAYAC, F
        goto    IB_DONGU
        bsf     SISTEM, I2C_HATA    ; Zaman aşımı
        return
IB_TAMAM:
        bcf     SSPIF
        return

; I2C_BOSTA_BEKLE: MSSP önceki işi bitirene kadar bekler (zaman aşımlı).
; Boşta = SSPCON2<4:0> (ACKEN RCEN PEN RSEN SEN) = 0 ve SSPSTAT.R_nW = 0
; W'yi bozar.
I2C_BOSTA_BEKLE:
        btfsc   SISTEM, I2C_HATA
        return
        clrf    I2C_SAYAC
IBO_DONGU:
        BANKSEL SSPCON2
        movf    BANKMASK(SSPCON2), W
        andlw   0x1F
        btfsc   BANKMASK(SSPSTAT), 2    ; R_nW = 1: gönderim sürüyor
        iorlw   0x01
        BANKSEL PIR1
        btfsc   ZERO
        return                      ; Boşta
        decfsz  I2C_SAYAC, F
        goto    IBO_DONGU
        bsf     SISTEM, I2C_HATA    ; Zaman aşımı
        return

I2C_BASLAT:
        call    I2C_BOSTA_BEKLE
        btfsc   SISTEM, I2C_HATA
        return
        bcf     SSPIF
        BANKSEL SSPCON2
        bsf     SEN                 ; START koşulu
        BANKSEL PIR1
        goto    I2C_BEKLE

; I2C_TEKRAR_BASLAT: Repeated START (RSEN) üretir
I2C_TEKRAR_BASLAT:
        call    I2C_BOSTA_BEKLE
        btfsc   SISTEM, I2C_HATA
        return
        bcf     SSPIF
        BANKSEL SSPCON2
        bsf     RSEN                ; Repeated START koşulu
        BANKSEL PIR1
        goto    I2C_BEKLE

; I2C_YAZ: W'deki byte'ı gönderir, slave ACK vermezse hata.
; I2C_BOSTA_BEKLE W'yi bozduğu için byte önce I2C_VERI'de saklanır.
I2C_YAZ:
        movwf   I2C_VERI
        call    I2C_BOSTA_BEKLE
        btfsc   SISTEM, I2C_HATA
        return
        bcf     SSPIF
        movf    I2C_VERI, W
        movwf   SSPBUF
        call    I2C_BEKLE
        BANKSEL SSPCON2
        btfsc   ACKSTAT             ; 1 = NACK (cevap yok)
        bsf     SISTEM, I2C_HATA    ; (SISTEM ortak RAM'de)
        BANKSEL PIR1
        return

; I2C_OKU_ACK / I2C_OKU_NACK: bir byte okur, W'de döndürür.
; Son byte'tan sonra NACK gönderilir (okumanın bittiğini bildirir).
I2C_OKU_ACK:
        clrf    I2C_ACK
        goto    I2C_OKU
I2C_OKU_NACK:
        movlw   1
        movwf   I2C_ACK
I2C_OKU:
        call    I2C_BOSTA_BEKLE
        btfsc   SISTEM, I2C_HATA
        retlw   0
        bcf     SSPIF
        BANKSEL SSPCON2
        bsf     RCEN                ; Alımı başlat
        BANKSEL PIR1
        call    I2C_BEKLE
        movf    SSPBUF, W
        movwf   I2C_VERI
        btfsc   SISTEM, I2C_HATA
        retlw   0
        bcf     SSPIF
        BANKSEL SSPCON2
        bcf     ACKDT
        btfsc   I2C_ACK, 0
        bsf     ACKDT
        bsf     ACKEN               ; ACK/NACK gönder
        BANKSEL PIR1
        call    I2C_BEKLE
        movf    I2C_VERI, W
        return

; I2C_BITIR: hata olsa bile her zaman denenir (hattı serbest bırakmak
; için). Hata varsa MSSP modülü kapatılıp açılarak sıfırlanır.
I2C_BITIR:
        bcf     SSPIF
        BANKSEL SSPCON2
        bsf     PEN                 ; STOP koşulu
        BANKSEL PIR1
        call    I2C_BEKLE
        btfss   SISTEM, I2C_HATA
        return
        bcf     SSPEN
        bsf     SSPEN
        bcf     BCLIF               ; Olası çarpışma (bus collision) bayrağı
        return

        END     RESET_VEKTORU
