"""
Hava Kalitesi İzleme ve Havalandırma Sistemi - PC Arayüzü
Introduction to Microcomputers - 2026-27 Güz Dönem Projesi

PIC16F877A  <--USART 9600 baud, 8N1-->  USB-UART modülü  <--USB-->  PC

Kurulum : pip install pyserial matplotlib      (tkinter Python ile birlikte gelir)
Çalıştır: python hava_kalitesi_arayuz.py

Donanım yokken port listesinden "SİMÜLASYON" seçilirse arayüz,
PIC gibi davranan SahtePIC sınıfıyla çalışır.
"""

import math
import random
import time
import tkinter as tk
from collections import deque
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure


# =====================================================================
# 1) PROTOKOL SABİTLERİ
# =====================================================================
BAUD = 9600

# PIC -> PC telemetri paketi (7 byte, 500 ms'de bir):
#   [0xAA, GAZ_H, GAZ_L, SICAKLIK, FAN, DURUM, CHK]
#   CHK = GAZ_H ^ GAZ_L ^ SICAKLIK ^ FAN ^ DURUM
TELEMETRI_BASLIK = 0xAA
TELEMETRI_BOY = 7

# PC -> PIC komut paketi (4 byte):
#   [0x55, KOMUT, DEGER, CHK]      CHK = KOMUT ^ DEGER
KOMUT_BASLIK = 0x55
CMD_FAN = 0x01           # DEGER: fan hızı % (0-100), sadece Manuel modda
CMD_MOD = 0x02           # DEGER: 0 = Oto, 1 = Manuel
CMD_SUSTUR = 0x03        # DEGER: 0 = alarm açık, 1 = sustur
CMD_UYARI_ESIK = 0x04    # DEGER: eşik / 4  (PIC tarafında x4 yapılır)
CMD_TEHLIKE_ESIK = 0x05  # DEGER: eşik / 4

# DURUM byte'ındaki seviye kodları (bit2-bit1)
SEVIYELER = {
    0: ("NORMAL", "#2e9e44"),
    1: ("UYARI", "#e0a800"),
    2: ("TEHLİKE", "#d62828"),
    3: ("ISINMA", "#5c7cfa"),
}

SIMULASYON = "SİMÜLASYON (donanımsız test)"
GRAFIK_NOKTA = 120       # 120 paket x 0.5 s = grafikte son 60 saniye
VERI_YOK_SURESI = 2.0    # 2 s geçerli paket gelmezse "veri yok" uyarısı
VARSAYILAN_UYARI = 400   # PIC'teki başlangıç eşikleriyle aynı olmalı
VARSAYILAN_TEHLIKE = 700


# =====================================================================
# 2) PAKET FONKSİYONLARI
# =====================================================================
def xor_checksum(veri):
    """Verilen byte'ların XOR'unu alır (PIC tarafıyla aynı hesap)."""
    chk = 0
    for b in veri:
        chk ^= b
    return chk


def telemetri_coz(paket):
    """Doğrulanmış 7 byte'lık paketi okunabilir bir sözlüğe çevirir."""
    gaz = (paket[1] << 8) | paket[2]              # 10-bit ADC = ADRESH:ADRESL
    sicaklik = paket[3]
    if sicaklik > 127:                            # işaretli 8-bit (eksi dereceler)
        sicaklik -= 256
    durum = paket[5]
    return {
        "gaz": gaz,
        "sicaklik": sicaklik,
        "fan": paket[4],                          # % 0-100
        "manuel": bool(durum & 0x01),             # bit0
        "seviye": (durum >> 1) & 0x03,            # bit2-bit1
        "susturuldu": bool(durum & 0x08),         # bit3
        "mod_butonu": bool(durum & 0x10),         # bit4 (1 = basılı)
        "sustur_butonu": bool(durum & 0x20),      # bit5 (1 = basılı)
        "sensor_hata": bool(durum & 0x40),        # bit6 (1 = LM75 cevap vermiyor)
    }


def komut_paketi(komut, deger):
    """PIC'e gidecek 4 byte'lık komut paketini oluşturur."""
    deger &= 0xFF
    return bytes([KOMUT_BASLIK, komut, deger, komut ^ deger])


# =====================================================================
# 3) SAHTE PIC (donanım yokken test için)
#    pyserial'in Serial nesnesindeki in_waiting, read(), write() ve
#    close()'u taklit eder; arayüz gerçek porttan farkını anlamaz.
# =====================================================================
class SahtePIC:
    def __init__(self):
        self.baslangic = time.time()
        self.son_gonderim = 0.0
        self.giden = bytearray()     # PIC -> PC (arayüzün okuyacağı byte'lar)
        self.gelen = bytearray()     # PC -> PIC (arayüzün yazdığı komutlar)
        self.manuel = False
        self.manuel_fan = 0
        self.susturuldu = False
        self.uyari_esik = VARSAYILAN_UYARI
        self.tehlike_esik = VARSAYILAN_TEHLIKE
        self.seviye = 3              # açılışta ISINMA

    # ---- pyserial ile aynı arayüz ----
    @property
    def in_waiting(self):
        self._zamani_ilerlet()
        return len(self.giden)

    def read(self, n):
        veri = bytes(self.giden[:n])
        del self.giden[:n]
        return veri

    def write(self, veri):
        self.gelen += veri
        self._komutlari_isle()
        return len(veri)

    def close(self):
        pass

    # ---- PIC davranışı ----
    def _zamani_ilerlet(self):
        if time.time() - self.son_gonderim >= 0.5:      # Timer1: 5 x 100 ms
            self.son_gonderim = time.time()
            self.giden += self._telemetri_uret()

    def _telemetri_uret(self):
        t = time.time() - self.baslangic
        gaz = int(450 + 330 * math.sin(t / 8) + random.randint(-15, 15))
        gaz = max(0, min(1023, gaz))
        sicaklik = int(round(24 + 2 * math.sin(t / 20)))

        # Durum makinesi (histerezis 20): yükselirken eşikte geçer,
        # düşerken eşiğin 20 altına inmesini bekler
        if t < 5:
            yeni = 3
        else:
            if gaz >= self.tehlike_esik:
                yeni = 2
            elif gaz >= self.uyari_esik:
                yeni = 1
            else:
                yeni = 0
            if self.seviye in (1, 2) and yeni < self.seviye:
                esik = self.tehlike_esik if self.seviye == 2 else self.uyari_esik
                if gaz >= esik - 20:
                    yeni = self.seviye
        self.seviye = yeni

        if self.manuel:
            fan = self.manuel_fan
        else:
            fan = {0: 20, 1: 60, 2: 100, 3: 0}[self.seviye]

        durum = (int(self.manuel)
                 | (self.seviye << 1)
                 | (int(self.susturuldu) << 3))
        veri = [gaz >> 8, gaz & 0xFF, sicaklik & 0xFF, fan, durum]
        paket = bytes([TELEMETRI_BASLIK] + veri + [xor_checksum(veri)])

        # Ara sıra paketi bozar: hatalı paket sayacını ve
        # yeniden senkronizasyonu test etmek için
        if random.random() < 0.03:
            paket = paket[:3] + bytes([paket[3] ^ 0x5A]) + paket[4:]
        return paket

    def _komutlari_isle(self):
        while len(self.gelen) >= 4:
            if self.gelen[0] != KOMUT_BASLIK:
                del self.gelen[0]
                continue
            _, komut, deger, chk = self.gelen[:4]
            del self.gelen[:4]
            if komut ^ deger != chk:
                continue                                  # hatalı paket atılır
            if komut == CMD_FAN and self.manuel:
                self.manuel_fan = min(deger, 100)
            elif komut == CMD_MOD:
                self.manuel = bool(deger)
            elif komut == CMD_SUSTUR:
                self.susturuldu = bool(deger)
            elif komut == CMD_UYARI_ESIK:
                self.uyari_esik = deger * 4
            elif komut == CMD_TEHLIKE_ESIK:
                self.tehlike_esik = deger * 4


# =====================================================================
# 4) ARAYÜZ
# =====================================================================
class Arayuz:
    def __init__(self, root):
        self.root = root
        self.root.title("Hava Kalitesi İzleme ve Havalandırma Sistemi")
        self.root.geometry("1180x720")
        self.root.minsize(1000, 640)

        self.port = None                 # serial.Serial veya SahtePIC
        self.tampon = bytearray()        # porttan gelen, henüz çözülmemiş byte'lar
        self.hatali_paket = 0
        self.gecerli_paket = 0
        self.son_paket_zamani = 0.0
        self.baglanti_zamani = 0.0
        self.susturuldu = False
        self.sensor_hata_bildirildi = False
        self.mod_komut_zamani = 0.0      # son mod komutunun gönderildiği an
        self.beklenen_mod = None         # PIC'ten beklenen mod (komut sonrası)
        self.uyari_esik = VARSAYILAN_UYARI
        self.tehlike_esik = VARSAYILAN_TEHLIKE

        # Grafik verileri (deque: dolunca en eski veri otomatik silinir)
        self.zamanlar = deque(maxlen=GRAFIK_NOKTA)
        self.gaz_verisi = deque(maxlen=GRAFIK_NOKTA)
        self.sicaklik_verisi = deque(maxlen=GRAFIK_NOKTA)

        self._ust_cubuk()
        govde = ttk.Frame(root, padding=(10, 0, 10, 10))
        govde.pack(fill="both", expand=True)
        sol = ttk.Frame(govde, width=330)
        sol.pack(side="left", fill="y", padx=(0, 10))
        sol.pack_propagate(False)
        self._izleme_paneli(sol)
        self._kontrol_paneli(sol)
        sag = ttk.Frame(govde)
        sag.pack(side="left", fill="both", expand=True)
        self._grafik(sag)
        self._kayit_kutusu(sag)

        self.kontrolleri_ayarla(False)
        self.root.protocol("WM_DELETE_WINDOW", self.kapat)
        self.dongu()                     # 50 ms'lik okuma döngüsünü başlat

    # ----------------------------------------------------------------
    # 4.1 Ekran parçaları
    # ----------------------------------------------------------------
    def _ust_cubuk(self):
        ust = ttk.Frame(self.root, padding=10)
        ust.pack(fill="x")
        ttk.Label(ust, text="COM Port:").pack(side="left")
        self.port_secimi = ttk.Combobox(ust, width=32, state="readonly")
        self.port_secimi.pack(side="left", padx=5)
        ttk.Button(ust, text="Yenile", command=self.portlari_listele).pack(side="left")
        self.baglan_butonu = ttk.Button(ust, text="Bağlan", command=self.baglan_kes)
        self.baglan_butonu.pack(side="left", padx=10)
        self.baglanti_etiketi = tk.Label(ust, text="● Bağlı değil", fg="gray",
                                         font=("Segoe UI", 10, "bold"))
        self.baglanti_etiketi.pack(side="left", padx=10)
        self.paket_etiketi = ttk.Label(ust, text="Geçerli: 0 | Hatalı: 0")
        self.paket_etiketi.pack(side="right")
        self.portlari_listele()

    def _izleme_paneli(self, ana):
        kutu = ttk.LabelFrame(ana, text="Anlık Durum", padding=10)
        kutu.pack(fill="x")

        self.seviye_etiketi = tk.Label(kutu, text="—", bg="#cccccc", fg="white",
                                       font=("Segoe UI", 20, "bold"), pady=6)
        self.seviye_etiketi.pack(fill="x", pady=(0, 8))

        self.degerler = {}
        for anahtar, baslik in [("gaz", "Gaz seviyesi (0-1023)"),
                                ("sicaklik", "Sıcaklık"),
                                ("fan", "Fan hızı"),
                                ("mod", "Çalışma modu")]:
            satir = ttk.Frame(kutu)
            satir.pack(fill="x", pady=1)
            ttk.Label(satir, text=baslik).pack(side="left")
            etiket = ttk.Label(satir, text="—", font=("Segoe UI", 11, "bold"))
            etiket.pack(side="right")
            self.degerler[anahtar] = etiket

        # Kartın üstündeki LED'ler, buzzer ve butonların ekrandaki karşılığı
        self.gosterge = tk.Canvas(kutu, height=66, highlightthickness=0)
        self.gosterge.pack(fill="x", pady=(8, 0))
        self.isiklar = {}
        for i, (ad, renk) in enumerate([("Yeşil", "#2e9e44"), ("Sarı", "#e0a800"),
                                        ("Kırmızı", "#d62828"), ("Buzzer", "#7048e8")]):
            x = 12 + i * 50
            self.isiklar[ad] = (self.gosterge.create_oval(x, 6, x + 22, 28,
                                                          fill="#dddddd", outline="#999"),
                                renk)
            self.gosterge.create_text(x + 11, 42, text=ad, font=("Segoe UI", 8))
        for i, ad in enumerate(["RB0\nMod", "RB1\nSustur"]):
            x = 222 + i * 58
            self.isiklar[ad] = (self.gosterge.create_rectangle(x, 8, x + 18, 26,
                                                               fill="#dddddd", outline="#999"),
                                "#1c7ed6")
            self.gosterge.create_text(x + 9, 46, text=ad, font=("Segoe UI", 8), justify="center")

    def _kontrol_paneli(self, ana):
        kutu = ttk.LabelFrame(ana, text="Uzaktan Kontrol", padding=10)
        kutu.pack(fill="x", pady=(10, 0))

        # Mod seçimi
        ttk.Label(kutu, text="Mod:").grid(row=0, column=0, sticky="w")
        self.mod_degiskeni = tk.IntVar(value=0)
        self.mod_oto = ttk.Radiobutton(kutu, text="Otomatik", value=0,
                                       variable=self.mod_degiskeni, command=self.mod_gonder)
        self.mod_manuel = ttk.Radiobutton(kutu, text="Manuel", value=1,
                                          variable=self.mod_degiskeni, command=self.mod_gonder)
        self.mod_oto.grid(row=0, column=1, sticky="w")
        self.mod_manuel.grid(row=0, column=2, sticky="w")

        # Fan hızı (sadece Manuel modda aktif)
        ttk.Label(kutu, text="Fan (%):").grid(row=1, column=0, sticky="w", pady=(8, 0))
        self.fan_degiskeni = tk.IntVar(value=0)
        self.fan_kaydirici = tk.Scale(kutu, from_=0, to=100, orient="horizontal",
                                      variable=self.fan_degiskeni, length=200)
        self.fan_kaydirici.grid(row=1, column=1, columnspan=2, sticky="we")
        # Her harekette değil, fare bırakılınca 1 komut gönder
        self.fan_kaydirici.bind("<ButtonRelease-1>", lambda e: self.fan_gonder())

        # Eşikler
        ttk.Label(kutu, text="Uyarı eşiği:").grid(row=2, column=0, sticky="w", pady=(8, 0))
        self.uyari_girisi = ttk.Spinbox(kutu, from_=0, to=1020, increment=4, width=8)
        self.uyari_girisi.set(VARSAYILAN_UYARI)
        self.uyari_girisi.grid(row=2, column=1, sticky="w", pady=(8, 0))
        ttk.Label(kutu, text="Tehlike eşiği:").grid(row=3, column=0, sticky="w", pady=(4, 0))
        self.tehlike_girisi = ttk.Spinbox(kutu, from_=0, to=1020, increment=4, width=8)
        self.tehlike_girisi.set(VARSAYILAN_TEHLIKE)
        self.tehlike_girisi.grid(row=3, column=1, sticky="w", pady=(4, 0))
        self.esik_butonu = ttk.Button(kutu, text="Eşikleri Gönder", command=self.esik_gonder)
        self.esik_butonu.grid(row=2, column=2, rowspan=2, sticky="nsew", pady=(8, 0))

        # Alarm susturma
        self.sustur_butonu = ttk.Button(kutu, text="🔇 Alarmı Sustur", command=self.sustur_gonder)
        self.sustur_butonu.grid(row=4, column=0, columnspan=3, sticky="we", pady=(12, 0))
        kutu.columnconfigure(2, weight=1)

    def _grafik(self, ana):
        self.figur = Figure(figsize=(7, 4.6), dpi=100)
        self.gaz_ekseni = self.figur.add_subplot(211)
        self.sicaklik_ekseni = self.figur.add_subplot(212, sharex=self.gaz_ekseni)
        self.gaz_cizgisi, = self.gaz_ekseni.plot([], [], color="#1c7ed6", lw=1.8)
        self.uyari_cizgisi = self.gaz_ekseni.axhline(self.uyari_esik, color="#e0a800",
                                                     ls="--", lw=1, label="Uyarı eşiği")
        self.tehlike_cizgisi = self.gaz_ekseni.axhline(self.tehlike_esik, color="#d62828",
                                                       ls="--", lw=1, label="Tehlike eşiği")
        self.gaz_ekseni.set_ylim(0, 1023)
        self.gaz_ekseni.set_ylabel("Gaz (ADC)")
        self.gaz_ekseni.legend(loc="upper left", fontsize=8)
        self.gaz_ekseni.grid(alpha=0.3)
        self.sicaklik_cizgisi, = self.sicaklik_ekseni.plot([], [], color="#e8590c", lw=1.8)
        self.sicaklik_ekseni.set_ylim(15, 35)        # veri gelmeden önceki boş görünüm
        self.gaz_ekseni.set_xlim(0, 60)
        self.sicaklik_ekseni.set_ylabel("Sıcaklık (°C)")
        self.sicaklik_ekseni.set_xlabel("Zaman (s)")
        self.sicaklik_ekseni.grid(alpha=0.3)
        self.figur.tight_layout()
        self.tuval = FigureCanvasTkAgg(self.figur, master=ana)
        self.tuval.get_tk_widget().pack(fill="both", expand=True)

    def _kayit_kutusu(self, ana):
        self.kayit = tk.Text(ana, height=6, font=("Consolas", 9), state="disabled")
        self.kayit.pack(fill="x", pady=(8, 0))

    # ----------------------------------------------------------------
    # 4.2 Bağlantı yönetimi
    # ----------------------------------------------------------------
    def portlari_listele(self):
        portlar = [p.device for p in serial.tools.list_ports.comports()]
        self.port_secimi["values"] = portlar + [SIMULASYON]
        self.port_secimi.set(portlar[0] if portlar else SIMULASYON)

    def baglan_kes(self):
        if self.port is None:
            self.baglan()
        else:
            self.baglantiyi_kes("Bağlantı kullanıcı tarafından kesildi.")

    def baglan(self):
        secim = self.port_secimi.get()
        try:
            if secim == SIMULASYON:
                self.port = SahtePIC()
            else:
                # timeout=0: read() beklemez, ne varsa hemen döndürür
                self.port = serial.Serial(secim, BAUD, timeout=0)
        except serial.SerialException as hata:
            messagebox.showerror("Port açılamadı",
                                 f"{secim} açılamadı.\n\n{hata}\n\n"
                                 "Kablo takılı mı, port başka programda açık mı?")
            self.port = None
            return
        self.tampon.clear()
        self.hatali_paket = self.gecerli_paket = 0
        self.baglanti_zamani = time.time()
        self.son_paket_zamani = time.time()
        self.zamanlar.clear(); self.gaz_verisi.clear(); self.sicaklik_verisi.clear()
        self.baglan_butonu.config(text="Bağlantıyı Kes")
        self.port_secimi.config(state="disabled")
        self.kontrolleri_ayarla(True)
        self.log(f"{secim} portuna bağlanıldı ({BAUD} baud).")

    def baglantiyi_kes(self, mesaj):
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass
        self.port = None
        self.baglan_butonu.config(text="Bağlan")
        self.port_secimi.config(state="readonly")
        self.baglanti_etiketi.config(text="● Bağlı değil", fg="gray")
        self.kontrolleri_ayarla(False)
        self.log(mesaj)

    def kontrolleri_ayarla(self, aktif):
        durum = "normal" if aktif else "disabled"
        for w in (self.mod_oto, self.mod_manuel, self.esik_butonu, self.sustur_butonu):
            w.config(state=durum)
        # Fan kaydırıcısı sadece bağlıyken VE Manuel moddayken açık
        manuel = aktif and self.mod_degiskeni.get() == 1
        self.fan_kaydirici.config(state="normal" if manuel else "disabled")

    # ----------------------------------------------------------------
    # 4.3 Ana döngü: 50 ms'de bir porttan oku, paketleri çöz
    # ----------------------------------------------------------------
    def dongu(self):
        if self.port is not None:
            try:
                bekleyen = self.port.in_waiting
                if bekleyen:
                    self.tampon += self.port.read(bekleyen)
            except (serial.SerialException, OSError) as hata:
                # USB kablosu çekilince buraya düşer, program çökmez
                self.baglantiyi_kes(f"HATA: Bağlantı koptu ({hata})")
                messagebox.showwarning("Bağlantı koptu",
                                       "Seri port bağlantısı kesildi.\n"
                                       "Kabloyu kontrol edip tekrar bağlanın.")
            else:
                for veri in self.paketleri_ayikla():
                    self.ekrani_guncelle(veri)
                self.baglanti_durumunu_guncelle()
        self.root.after(50, self.dongu)

    def paketleri_ayikla(self):
        """Tampondaki byte'lardan geçerli 7 byte'lık paketleri çıkarır."""
        paketler = []
        while True:
            # 1) 0xAA başlığına kadar olan byte'ları at
            konum = self.tampon.find(bytes([TELEMETRI_BASLIK]))
            if konum < 0:
                self.tampon.clear()
                break
            del self.tampon[:konum]
            # 2) Paketin tamamı henüz gelmediyse bir sonraki turu bekle
            if len(self.tampon) < TELEMETRI_BOY:
                break
            paket = self.tampon[:TELEMETRI_BOY]
            # 3) Checksum kontrolü
            if xor_checksum(paket[1:6]) == paket[6]:
                paketler.append(telemetri_coz(paket))
                del self.tampon[:TELEMETRI_BOY]
                self.gecerli_paket += 1
            else:
                # Hatalı: bu 0xAA gerçek başlık değilmiş, 1 byte kaydırıp tekrar ara
                del self.tampon[:1]
                self.hatali_paket += 1
        return paketler

    def baglanti_durumunu_guncelle(self):
        gecen = time.time() - self.son_paket_zamani
        if gecen > VERI_YOK_SURESI:
            self.baglanti_etiketi.config(text=f"● Veri gelmiyor ({gecen:.0f} s)", fg="#d62828")
        else:
            self.baglanti_etiketi.config(text="● Bağlı, veri akıyor", fg="#2e9e44")
        self.paket_etiketi.config(
            text=f"Geçerli: {self.gecerli_paket} | Hatalı: {self.hatali_paket}")

    # ----------------------------------------------------------------
    # 4.4 Gelen veriyi ekrana yansıt
    # ----------------------------------------------------------------
    def ekrani_guncelle(self, v):
        self.son_paket_zamani = time.time()
        self.susturuldu = v["susturuldu"]

        ad, renk = SEVIYELER[v["seviye"]]
        self.seviye_etiketi.config(text=ad, bg=renk)
        self.degerler["gaz"].config(text=str(v["gaz"]))
        if v["sensor_hata"]:
            # PIC sensörden okuyamıyor: eski/sahte değeri gösterme
            self.degerler["sicaklik"].config(text="Sensör yok!", foreground="#d62828")
            if not self.sensor_hata_bildirildi:
                self.log("UYARI: Sıcaklık sensörü (LM75) cevap vermiyor! "
                         "SDA/SCL kablolarını, pull-up'ları ve beslemeyi kontrol edin.")
                self.sensor_hata_bildirildi = True
        else:
            self.degerler["sicaklik"].config(text=f"{v['sicaklik']} °C", foreground="")
            if self.sensor_hata_bildirildi:
                self.log("Sıcaklık sensörü tekrar cevap veriyor.")
                self.sensor_hata_bildirildi = False
        self.degerler["fan"].config(text=f"% {v['fan']}")
        self.degerler["mod"].config(text="Manuel" if v["manuel"] else "Otomatik")

        # LED'ler: seviyeye göre (Isınmada sarı yanıp söner)
        yanip_son = int(time.time() * 2) % 2 == 0
        self.isik("Yeşil", v["seviye"] == 0)
        self.isik("Sarı", v["seviye"] == 1 or (v["seviye"] == 3 and yanip_son))
        self.isik("Kırmızı", v["seviye"] == 2)
        self.isik("Buzzer", v["seviye"] == 2 and not v["susturuldu"])
        self.isik("RB0\nMod", v["mod_butonu"])
        self.isik("RB1\nSustur", v["sustur_butonu"])

        # Mod fiziksel butonla da değişebilir: ekrandaki seçimi PIC'e uydur.
        # Ama mod komutu yeni gönderildiyse PIC'e 1.5 s süre tanı; komuttan
        # önce yola çıkmış eski paketler seçimi geri çevirmesin.
        if time.time() - self.mod_komut_zamani > 1.5:
            if self.beklenen_mod is not None and int(v["manuel"]) != self.beklenen_mod:
                self.log("UYARI: PIC mod komutunu uygulamadı! "
                         "Komut PIC'e ulaşmıyor olabilir (RX kablosu / USART alımı).")
            self.beklenen_mod = None
            if self.mod_degiskeni.get() != int(v["manuel"]):
                self.mod_degiskeni.set(int(v["manuel"]))
                self.kontrolleri_ayarla(True)
        # Otomatik modda kaydırıcı PIC'in seçtiği hızı göstersin
        if self.mod_degiskeni.get() == 0 and not v["manuel"]:
            self.fan_degiskeni.set(v["fan"])

        self.sustur_butonu.config(text="🔔 Alarmı Aç" if v["susturuldu"]
                                  else "🔇 Alarmı Sustur")

        # Grafik
        self.zamanlar.append(time.time() - self.baglanti_zamani)
        self.gaz_verisi.append(v["gaz"])
        # Sensör yokken grafiğe boşluk (NaN) koy, sahte 0 çizilmesin
        self.sicaklik_verisi.append(float("nan") if v["sensor_hata"] else v["sicaklik"])
        self.grafigi_ciz()

    def isik(self, ad, acik):
        nesne, renk = self.isiklar[ad]
        self.gosterge.itemconfig(nesne, fill=renk if acik else "#dddddd")

    def grafigi_ciz(self):
        x = list(self.zamanlar)
        self.gaz_cizgisi.set_data(x, list(self.gaz_verisi))
        self.sicaklik_cizgisi.set_data(x, list(self.sicaklik_verisi))
        sol = max(0, x[-1] - 60)
        self.gaz_ekseni.set_xlim(sol, sol + 60)
        gecerli = [t for t in self.sicaklik_verisi if not math.isnan(t)]
        if gecerli:
            self.sicaklik_ekseni.set_ylim(min(gecerli) - 2, max(gecerli) + 2)
        self.tuval.draw_idle()

    # ----------------------------------------------------------------
    # 4.5 Komut gönderme
    # ----------------------------------------------------------------
    def komut_gonder(self, komut, deger, aciklama):
        if self.port is None:
            return
        paket = komut_paketi(komut, deger)
        try:
            self.port.write(paket)
        except (serial.SerialException, OSError) as hata:
            self.baglantiyi_kes(f"HATA: Komut gönderilemedi ({hata})")
            return
        self.log(f"→ {aciklama}   [{' '.join(f'{b:02X}' for b in paket)}]")

    def mod_gonder(self):
        manuel = self.mod_degiskeni.get()
        self.mod_komut_zamani = time.time()
        self.beklenen_mod = manuel
        self.komut_gonder(CMD_MOD, manuel, "Mod: " + ("Manuel" if manuel else "Otomatik"))
        self.kontrolleri_ayarla(True)

    def fan_gonder(self):
        if self.mod_degiskeni.get() == 1:
            hiz = self.fan_degiskeni.get()
            self.komut_gonder(CMD_FAN, hiz, f"Fan hızı: %{hiz}")

    def esik_gonder(self):
        try:
            uyari = int(self.uyari_girisi.get())
            tehlike = int(self.tehlike_girisi.get())
        except ValueError:
            messagebox.showerror("Geçersiz değer", "Eşikler tam sayı olmalı.")
            return
        if not (0 <= uyari < tehlike <= 1020):
            messagebox.showerror("Geçersiz değer",
                                 "Şart: 0 ≤ uyarı eşiği < tehlike eşiği ≤ 1020")
            return
        # 10-bit eşik 1 byte'a sığmaz: 4'e bölüp gönderiyoruz, PIC 4 ile çarpıyor
        self.komut_gonder(CMD_UYARI_ESIK, uyari // 4, f"Uyarı eşiği: {uyari // 4 * 4}")
        self.komut_gonder(CMD_TEHLIKE_ESIK, tehlike // 4, f"Tehlike eşiği: {tehlike // 4 * 4}")
        self.uyari_esik, self.tehlike_esik = uyari // 4 * 4, tehlike // 4 * 4
        self.uyari_girisi.set(self.uyari_esik)        # ekranda gerçekten gidenler görünsün
        self.tehlike_girisi.set(self.tehlike_esik)
        self.uyari_cizgisi.set_ydata([self.uyari_esik] * 2)
        self.tehlike_cizgisi.set_ydata([self.tehlike_esik] * 2)
        self.tuval.draw_idle()

    def sustur_gonder(self):
        yeni = 0 if self.susturuldu else 1
        self.komut_gonder(CMD_SUSTUR, yeni, "Alarm susturuldu" if yeni else "Alarm açıldı")

    # ----------------------------------------------------------------
    # 4.6 Yardımcılar
    # ----------------------------------------------------------------
    def log(self, mesaj):
        self.kayit.config(state="normal")
        self.kayit.insert("end", time.strftime("%H:%M:%S  ") + mesaj + "\n")
        self.kayit.see("end")
        self.kayit.config(state="disabled")

    def kapat(self):
        if self.port is not None:
            self.port.close()
        self.root.destroy()


if __name__ == "__main__":
    pencere = tk.Tk()
    Arayuz(pencere)
    pencere.mainloop()
