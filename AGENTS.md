---
description: Pełny kontekst projektu, ustalenia z dotychczasowej rozmowy, zasady pisania pracy inżynierskiej AGH oraz plan pozostałych testów AGV dla agenta kontynuującego pracę na drugim urządzeniu.
---

# Kontekst projektu i przekazanie pracy — Praca inżynierska AGH (AGV Mecanum)

Ten plik służy do płynnego kontynuowania pracy w Antigravity na drugim urządzeniu (np. laptopie w laboratorium przy robocie) bez utraty dotychczasowych ustaleń.

## 1. Dane formalne i podział ról

- **Autor:** Dawid Piecuch (AGH, WEAIiIB, Katedra Automatyki i Inżynierii Biomedycznej, kierunek: Technologie Przemysłu 4.0, 2026)
- **Opiekun pracy:** prof. dr hab. inż. Paweł Skruch
- **Tytuł pracy:** *Projekt algorytmów sterowania ruchem oraz aplikacji użytkownika dla wielokierunkowego pojazdu typu AGV*
- **Repozytorium GitHub:** `https://github.com/Piecuch21/agv-mecanum-thesis.git` (gałąź `main`)
- **Ścisły podział obowiązków (KLUCZOWE):**
  - Autor realizuje **wyłącznie warstwę programistyczną, algorytmiczną i komunikacyjną** (firmware ESP32-S3, protokół UDP, aplikacja PC w Pythonie, analiza pomiarów).
  - Konstrukcję mechaniczną i bazę sprzętową realizuje **kolega w ramach równoległego projektu w Kole Naukowym SENSOR**.
  - **NIE dodawać** opisów konstrukcji mechanicznej, CAD-a, doboru silników ani obliczeń wytrzymałościowych. Widoczny na zdjęciu `platforma_agv.jpg` skaner RPLIDAR i komputer jednopłytkowy należą do docelowej rozbudowy pod przyszłą autonomię i pozostają poza zakresem tej pracy (wyjaśniono w Rozdz. 3).

## 2. Zasady współpracy i styl pracy (ustalone z użytkownikiem)

- **Krok po kroku:** przed wprowadzeniem większych zmian w plikach `.tex` zawsze przedstaw krótki plan i zapytaj użytkownika o akceptację.
- **Styl językowy (BARDZO WAŻNE):**
  - Wysoki standard akademicki AGH: język polski, **forma bezosobowa**, jednostki SI, spójna terminologia.
  - **Krótkie, czytelne akapity (2–4 zdania)** oraz przejrzyste wypunktowania z pogrubionymi początkami (`\item \textbf{...}: ...`) — styl spójny z Rozdziałami 1–5.
  - **Nie przeładowywać prozy żargonem kodowym:** nie wklejać do tekstu ciągłego nazw wewnętrznych zmiennych, blokad wątkowych, funkcji pomocniczych ani flag kompilatora. Znacznik `\texttt{...}` stosować oszczędnie (nazwy plików, piny w tabeli, ramki protokołu `PID`/`YAW`/`RESET`, klawisze `WASD`/`Q`/`E`/`STOP`, tryb `RAW`).
- **Spójne nazewnictwo w całej pracy:**
  - Oznaczenia czterech kół wyłącznie: **`LP`**, **`PP`**, **`LT`**, **`PT`** (NIE `FL/FR/RL/RR`).
  - Aplikacja PC: **`agv_joystick.py`** (NIE stara nazwa `joystick_agv.py`).
  - Plik kalibracji: **`wheel_trim.json`**.
  - Środowisko firmware: **`PlatformIO`** (`platformio.ini`), mikrokontroler: **`ESP32-S3`** (`ESP32-S3-DevKitC-1`).
- **Struktura końcowa:** praca **kończy się na Bibliografii** — użytkownik celowo zrezygnował z załączników (`zalaczniki.tex` zostało usunięte; nie dodawać `\appendix`).
- **Kompilacja LaTeX (Overleaf, `pdfLaTeX` + `biber`):**
  - Pakiety w `thesis/main.tex`: `inputenc`, `fontenc`, `babel[polish]`, `lmodern`, `tikz`, `amsmath`, `geometry`, `setspace`, `graphicx`, `biblatex` (`backend=biber, style=numeric, sorting=none`), `hyperref`. Nie używać `siunitx` ani `booktabs` bez dodania pakietu — trzymać konwencję `$25\,\mathrm{ms}$`, `$0{,}45$` i standardowych tabel `tabular` mieszczących się w szerokości tekstu `15,5 cm`.
  - **Pułapka `babel[polish]`:** nie pisać prostego cudzysłowu `"` przed literami `a,c,e,l,n,o,s,z,r` (bo np. `"s` zamieni się na `ś`); stosować `,,...''` lub `\textquotedbl`.
  - Po zmianach w `thesis/` podawać użytkownikowi dokładną listę zmienionych plików do wrzucenia do Overleafa.
- **Rzetelność i bezpieczeństwo:**
  - **Nigdy nie zmyślać** wyników pomiarów ani pozycji bibliograficznych (każde nowe źródło w `bibliografia.bib` zweryfikować).
  - **Nigdy nie commitować** `secrets.h`, `**/secrets.h`, `.pio/`, `.vscode/` ani dużych logów `pc_app/logs/*.csv` (wszystkie są wykluczone w `.gitignore`).

## 3. Fakty techniczne z kodu (stan aktualny w repozytorium)

### `firmware/` (`platformio.ini`, `src/main.cpp`)
- Płytka: `esp32-s3-devkitc-1` (N8R8, `qio_opi`, Flash 8 MB, PSRAM, USB CDC, `115200 b/s`), PlatformIO + Arduino-ESP32.
- Piny i kanały LEDC (20 kHz, 8-bit, **odwrócona logika** `INVERT_PWM = true`: 3,3 V = STOP, 0 V = max):
  - `LP`: PWM `GPIO47` (LEDC 0), DIR `GPIO21` (`invertDir=true`), FG `GPIO48` *(współdzielony z diodą RGB)*
  - `LT`: PWM `GPIO41` (LEDC 2), DIR `GPIO40` (`invertDir=true`), FG `GPIO42` *(piny JTAG)*
  - `PP`: PWM `GPIO10` (LEDC 4), DIR `GPIO9` (`invertDir=false`), FG `GPIO11`
  - `PT`: PWM `GPIO16` (LEDC 6), DIR `GPIO15` (`invertDir=false`), FG `GPIO17`
- Pomiar FG: `INPUT_PULLUP`, przerwania `RISING` (`IRAM_ATTR`), odczyt w sekcji krytycznej (`noInterrupts()`/`interrupts()`), filtr EMA ($\alpha = 0{,}45$).
- Pętla regulacji i odometrii: `25 ms` (`40 Hz`), `MAX_TICKS_PER_SEC = 660`, feedforward (`u_0 = 12`, `k_ff = 2,73`, `MIN_PWM = 20`), PID kół domyślny (`Kp = 0,18`, `Ki = 0,90`, `Kd = 0,012`, pochodna po pomiarze, clamping anti-windup `I ∈ [-60, 60]`, `D ∈ [-30, 30]`, korekta `[-80, 80]`), `DEADBAND_CMD = 8`, przerwa nawrotu `REVERSE_DEADTIME_MS = 60 ms`.
- Zewnętrzna pętla `Yaw PID` (`yawKp = 90`, `yawKi = 15`, `yawKd = 8`, `I ∈ [-15, 15]`, wyjście `[-25, 25]`), aktywna gdy `activeCount >= 2`, brak nawrotu i `|cmdRot| <= 8`.
- Odometria punktu środkowego: `METERS_PER_TICK = 0,0005 m`, `WHEEL_BASE_SUM = 0,25 m`.
- Wi-Fi `WIFI_STA` z `WiFi.setSleep(false)`, hasła w lokalnym `secrets.h`.
- Protokół UDP: RX `4210` (opróżnianie kolejki, natychmiastowe `RESET`, `PID,kp,ki,kd`, `YAW,0/1`, tylko najnowsza ramka `lp,lt,pp,pt`), TX `4211` (telemetria JSON co `100 ms` / `10 Hz`), `watchdog = 500 ms`.

### `pc_app/` (`agv_joystick.py`, `wheel_trim.json`, `analyze_logs.py`)
- `agv_joystick.py`: Python 3 wyłącznie ze standardową biblioteką (`tkinter`, `socket`, `threading`, `json`, `os`, `time`, `math`). Port `4211` wiązany z `SO_EXCLUSIVEADDRUSE`.
- Uproszczony dwukolumnowy interfejs: górny pasek (IP, `LINK: ONLINE/BRAK` próg `1,5 s`, `ZAPISZ KALIBRACJĘ`, `STOP`, wysyłane `[LP, LT, PP, PT]`), lewa kolumna (2 wirtualne joysticki `VirtualJoystick` z przyciąganiem 45°, limit mocy `10–100%`, klawiatura `WASD`/strzałki/`Q`/`E`/`Spacja`), prawa kolumna (PID + `Yaw PID`, suwaki `TRIM 50–120%` + `swap_mode`, panel testów `RAW`).
- **Ważne:** w obecnym GUI **nie ma** przycisku `RESET` ani podglądu mapy trajektorii na żywo — odometria i FG są rejestrowane co `100 ms` do 15-kolumnowych plików CSV w `pc_app/logs/drive_log_YYYYMMDD_HHMMSS.csv`.
- `wheel_trim.json`: zapisuje 10 parametrów (`trim_lp/lt/pp/pt`, `speed_pct`, `swap_mode`, `pid_kp/ki/kd`, `yaw_pid`).
- `analyze_logs.py`: gotowy, przetestowany skrypt (Matplotlib, NumPy, Pandas), który z logów CSV generuje wszystkie 5 wykresów PDF do `thesis/rysunki/` i wypisuje metryki do tabel 6.1–6.3.

## 4. Aktualny stan plików pracy (`thesis/`)

- **Gotowe w 100% (zweryfikowane, 0 błędów LaTeX):**
  - `main.tex`, `strona_tytulowa.tex` (naprawiony brak `bottomstuff` i spacja przy promotorze), `oswiadczenie.tex`, `streszczenie.tex` (PL + EN),
  - `rozdzial1_wstep.tex`, `rozdzial2_literatura.tex` (oznaczenia kół ujednolicone do `LP/PP/LT/PT`), `rozdzial3_wymagania.tex` (z wpiętym zdjęciem `rysunki/platforma_agv.jpg`), `rozdzial4_teoria.tex`, `rozdzial5_implementacja.tex` (przepisany w czystym stylu akademickim, wszystkie piny/parametry uzupełnione),
  - `bibliografia.bib`: **18 zweryfikowanych źródeł** (książki: Siegwart 2011, Åström & Hägglund 2006, Grega AGH 2004, Brzózka 2004; artykuły: Kubasáková 2026, Taheri 2015, Diegel 2002, Zeidis & Zimmermann 2019; standardy: RFC 768, RFC 8259, IEEE 802.11-2020; dokumentacje: ESP32-S3 TRM, Arduino-ESP32, PlatformIO, Python Tkinter; 3 źródła projektowe) — 18/18 zacytowanych w tekście.
- **Gotowa struktura, czekają na realne wyniki pomiarów z AGV:**
  - `rozdzial6_testy.tex` — pełny tekst 5 podrozdziałów + 4 tabele z komórkami `[do uzup.]` + zakomentowane bloki `figure` na zdjęcie stanowiska i 5 wykresów PDF.
  - `rozdzial7_podsumowanie.tex` — gotowy cały tekst 3 podrozdziałów + 1 komentarz `[DO UZUPEŁNIENIA PO POMIARACH]` na 2–3 zdania podsumowujące końcowe liczby z Rozdz. 6.
  - Uwaga: 4 stare pliki `drive_log_20261213_*.csv` (lokalne na pierwszym PC) były nagrane offline (same zera w odometrii i FG) — do Rozdziału 6 potrzebne są nowe nagrania przy `LINK: ONLINE`.

## 5. Co zostało do zrobienia (gdy użytkownik ma dostęp do AGV)

### A. Testy do nagrania na fizycznym AGV (`LINK: ONLINE` w `agv_joystick.py`)
1. **Seria A — Strojenie PID (`rozdzial6_testy.tex` sekcja 6.2 → Tabela 6.1 + 2 wykresy):**
   - 4 przejazdy na wprost po 3–4 s (stałe `speed_pct`, np. `40%` lub `50%`, klawisz `W`):
     1. Sam *feedforward*: `Kp=0, Ki=0, Kd=0`
     2. Wariant zachowawczy: np. `Kp=0.10, Ki=0.30, Kd=0.000`
     3. Wariant docelowy: `Kp=0.18, Ki=0.90, Kd=0.012` + szybki nawrót `W` (2 s) → `S` (2 s)
     4. Wariant zbyt agresywny: np. `Kp=0.45, Ki=2.20, Kd=0.030`
2. **Seria B — Dokładność wektorów ruchu (sekcja 6.3 → Tabela 6.2 + 2 wykresy):**
   - Linia bazowa `2,00 m` na podłodze, po 3 powtórzenia + pomiar miarką (rzeczywisty dystans, odchyłka boczna `[cm]`, końcowy skręt `[°]`):
     1. Przód `2,00 m` — `Yaw PID` OFF
     2. Przód `2,00 m` — `Yaw PID` ON
     3. Bok `2,00 m` — `Yaw PID` ON (`A`/`D`)
     4. Skos 45° `2,00 m` (`W+D`)
     5. Obrót w miejscu `360°` (`Q`/`E`) — przesunięcie środka `[cm]` + kąt `theta_deg` z logu
3. **Seria C — Wi-Fi / UDP i watchdog (sekcja 6.4 → Tabela 6.3 + wykres `dt`):**
   - `ping -n 100 <IP_ESP32>` z odległości ok. `3 m` i `8 m` (min/śr./maks. RTT, `%` utraty).
   - Test `watchdog` `500 ms`: nagłe rozłączenie Wi-Fi podczas ruchu i potwierdzenie `[WATCHDOG] Brak komend UDP > 500 ms -> STOP` na Serial Monitorze PlatformIO.

### B. Brakujące grafiki do `thesis/rysunki/`
- `aplikacja_pc.png` — pełny zrzut okna `agv_joystick.py` z zielonym `LINK: ONLINE` (odkomentować w `rozdzial5_implementacja.tex`).
- `stanowisko_testowe.jpg` — zdjęcie AGV na linii startowej `2,00 m` na podłodze (odkomentować w `rozdzial6_testy.tex`).
- *(Opcjonalnie)* `elektronika_esp32.jpg` (jeśli nie pokazujemy elektroniki, usunąć zakomentowany blok w Rozdz. 5) oraz ewentualna podmiana `platforma_agv.jpg`.

### C. Procedura dla agenta po dostarczeniu logów CSV i notatek
1. Uruchomić `python pc_app/analyze_logs.py --summary`, aby sprawdzić, które pliki mają `LIVE TELEMETRIA`.
2. Uruchomić `pc_app/analyze_logs.py` z flagami `--pid-compare`, `--four-wheels`, `--yaw-compare`, `--trajectories`, `--timing`, generując do `thesis/rysunki/`:
   - `wykres_pid_predkosc.pdf`, `wykres_cztery_kola.pdf`, `wykres_yaw_pid.pdf`, `wykres_trajektorie_xy.pdf`, `wykres_opoznienia_udp.pdf`.
3. Przedstawić użytkownikowi policzone metryki, uzupełnić `[do uzup.]` oraz akapity `[DO UZUPEŁNIENIA PO POMIARACH]` w `rozdzial6_testy.tex` i `rozdzial7_podsumowanie.tex`, odkomentować bloki `figure`.
4. Zwalidować składnię LaTeX, zrobić commit + push (bez `secrets.h` i `pc_app/logs/*.csv`) i wypisać listę plików do podmiany w Overleafie.
