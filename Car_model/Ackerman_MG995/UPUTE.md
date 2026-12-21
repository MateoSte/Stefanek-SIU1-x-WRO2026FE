# Ackermann upravljanje – MG995 + LEGO Technic + McQueen kotači

Prednji sklop za mali električni auto: servo MG995 stoji na nosaču koji se LEGO pinovima
spaja na Technic gredice. Ruka na 25T zupčaniku serva preko dvije spone okreće rukavce,
a u rukavcima se vrte osovinice s D-profilom na koje se nataknu kotači.
Sve je dizajnirano da se tiska **bez potpora**.

## 0. Prije tiskanja: izmjeri kotač (pomična mjerka)

Zadane mjere D-utora su **pretpostavka**:

| Mjera | Zadano | Gdje se mijenja |
|---|---|---|
| promjer D-utora (okrugli dio) | 5.0 mm | `D_DIA` |
| ravnina → suprotni rub | 4.0 mm | `D_FLAT` |
| dvostruki D (dvije ravnine)? | ne | `DOUBLE_D` |
| dubina glavine kotača | 8 mm | `WHEEL_HUB` |
| promjer kotača | 40 mm (najmanje ~36) | `WHEEL_D` |

Ako se mjere razlikuju, promijeni ih na vrhu `ackermann_gen.py` i pokreni
`python3 ackermann_gen.py` + `python3 export_print.py` (potreban `pip install cadquery trimesh`).
Može i u Fusionu: STEP datoteke su u mapi `step/`.

## 1. Redoslijed tiskanja

**Ploča 1 – `1_TEST_ploca.3mf` (~15 min)**
- `00_test_25T_zupcanik`: tri glavine s 1, 2 i 3 točkice = zračnost 0.00 / 0.10 / 0.20 mm.
  Natakni ih na zupčanik serva. Dobra je ona koja ide čvrsto, rukom, bez čekića i bez klimanja.
  Glavni dio `02_ruka_serva_25T` je napravljen sa zračnosti **0.10** (2 točkice). Ako ti
  odgovara druga, promijeni `SPL_CLR` i ponovno generiraj.
- `06/07/08_osovinica_D`: nominalna / uža (−0.1) / šira (+0.1). Utisni u kotač i
  zadrži onu koja sjeda čvrsto. Prsten mora kliziti po osovinici, ali ne smije labaviti.

**Ploča 2 – `2_GLAVNI_dijelovi.3mf`**
Na ploči su nosač, ruka serva, lijevi i desni rukavac, 2 spone, 2 osovinice (nominalne) i 2 prstena.
Ako je na testu pobijedila uža ili šira osovinica, zamijeni ih u Bambu Studiju (desni klik → Replace with STL).

## 2. Postavke u Bambu Studiju (X1 Carbon)

| | Preporuka |
|---|---|
| Materijal | **PETG** (žilaviji za osovinice i spone); PLA je dovoljan za demo |
| Podloga | Textured PEI |
| Visina sloja | 0.16 mm za cijelu ploču 2; **0.12 mm** za testnu ploču (zubi 25T su sitni) |
| Zidovi | 4 |
| Gornji/donji slojevi | 5 / 4 |
| Ispuna | 40 % gyroid |
| Po objektu | osovinice i prstenovi: **ispuna 100 %** (desni klik na objekt → Add settings → Strength) |
| Potpore | **isključene** (rupe za osovinicu su u obliku kapi, utor za prsten je otvoren prema podlozi) |
| Brim | samo za osovinice (Brim type: Outer only, 3 mm) jer je dodir s podlogom širok samo 4 mm |
| Elephant foot compensation | 0.15 mm (LEGO rupe nosača su na strani podloge) |

Orijentacija je već postavljena u STL-ovima:
- nosač je okrenut naopako (gornja ploha na podlozi),
- ruka serva stoji na dnu glavine, s utorom za zupčanik prema gore,
- rukavci stoje kako se i montiraju,
- osovinice leže na ravnini D-profila (slojevi idu po duljini, pa osovinica bolje podnosi savijanje).

## 3. Vijci i matice

| Kom | Dio | Za |
|---|---|---|
| 2 | M3×25 + M3 nyloc + 2 podloške | osi zglobova rukavaca (kingpin) |
| 4 | M3×12 + M3 nyloc (glava po mogućnosti niska, ISO 7380) | 4 zgloba spona |
| 4 | samourezni vijci iz kompleta serva | servo na nosač (rupe su izdužene ±1 mm) |
| 1 | središnji vijak iz kompleta serva | ruka serva na zupčanik |

Nyloc matice su tu namjerno: s njima se zglob pritegne samo do mjere kad se još slobodno okreće,
a neće se olabaviti od vibracija.

## 4. Sklapanje

1. **Servo** spusti u nosač **odozgo, zupčanikom prema dolje**. Tijelo serva ostaje iznad ploče,
   a usice serva leže na ploči. Pričvrsti ga s 4 vijka iz kompleta.
2. **Centriranje:** prije montaže ruke postavi servo u sredinu raspona (npr. `servo.write(90)`).
3. **Ruka serva:** natakni je na zupčanik tako da krak s dvije rupe gleda **prema naprijed**,
   paralelno s osi auta. Zatim pritegni središnji vijak odozdo.
4. **Rukavci:** M3×25 provuci odozdo kroz rukavac i ušicu nosača. Odozgo stavi podlošku
   i nyloc maticu, pa pritegni dok se rukavac još slobodno okreće.
   Lijevi i desni rukavac se razlikuju: krak rukavca gleda **unatrag i prema sredini**.
5. **Spone:** spone su **ispod** kraka serva i ispod kraka rukavca. Vijke M3×12 stavi odozgo,
   a nyloc maticu odozdo.
6. **Osovinica + prsten:** prsten gurni u utor rukavca odozdo. Osovinicu provuci izvana
   kroz rukavac i prsten, sve do kraja provrta. Prsten drži osovinicu da ne ispadne.
7. **Kotač** utisni na D-kraj osovinice. Ako je labav, dodaj kap ljepila na D-dio
   (ne na dio koji se vrti u rukavcu).
8. **LEGO:** prednja letva (7 rupa) i stražnja letva (5 rupa) imaju vertikalne Technic rupe
   na koraku od 8 mm. Između njih je točno 80 mm (10 modula), pa se uzdužne gredice
   mogu pinovima spojiti na obje.

## 5. Geometrija i kružno gibanje

- Razmak osi zglobova: 80 mm. Krak rukavca: 16 mm, nagnut za 21.8° prema sredini stražnje osovine.
- Ackermann je računat za **međuosovinski razmak 100 mm**: stražnja osovina mora biti 100 mm
  iza osi zglobova, što je **13 LEGO modula iza prednje letve**. Za drugi razmak promijeni
  `WHEELBASE`. Za demonstraciju kružnog gibanja i manje odstupanje je u redu.

| Kut serva od sredine | Unutarnji kotač | Vanjski kotač | Vanjski, idealno | Polumjer kruga (sredina stražnje osovine) |
|---|---|---|---|---|
| 10° | 8.6° | 7.6° | 7.7° | ~700 mm |
| 20° | 18.6° | 14.1° | 14.9° | ~340 mm |
| 25° | 24.6° | 16.9° | 18.5° | ~260 mm |
| 30° | 32.2° | 19.4° | 22.7° | ~200 mm |

**Ograniči servo na ±30° od sredine.** Iznad ~35° unutarnji krak ide prema mrtvoj točki
poluge (spona i krak se poravnaju) i upravljanje može zapeti.

Primjer za demo (ESP32 + ESP32Servo, Arduino IDE):

```cpp
#include <ESP32Servo.h>
Servo steer;
const int CENTER = 90;          // izmjeri stvarnu sredinu
const int MAXDEV = 30;          // nikad više od ±30°
void setSteer(int dev){ steer.write(CENTER + constrain(dev, -MAXDEV, MAXDEV)); }
void setup(){ steer.attach(11, 500, 2400); setSteer(0); delay(1000); setSteer(25); }  // krug ~0.5 m
void loop(){}
```

## 6. Visine (u odnosu na donju plohu ploče nosača)

Lice serva je na −6 mm, ruka serva i krakovi rukavaca na −14.8 do −10.8 mm, spone na −18.3 do −15.3 mm,
a os kotača na −8 mm. Najniži su vrhovi vijaka spona, na oko −23 mm, pa kotač mora imati
promjer barem ~36 mm. Uz kotač od 40 mm do tla ostaje ~5 mm.

## Datoteke

- `stl/` – svi dijelovi, već orijentirani za tisak
- `1_TEST_ploca.3mf`, `2_GLAVNI_dijelovi.3mf` – rasporedi za ploču 256×256 (otvori u Bambu Studiju, "Load geometry only")
- `step/` – za uređivanje u Fusionu
- `izvor/` – Python generator (`ackermann_gen.py`), simulacija poluge (`linkage.py`), izvoz (`export_print.py`)
- `pregled_sklopa.png` – sklop odozdo u tri položaja upravljanja
