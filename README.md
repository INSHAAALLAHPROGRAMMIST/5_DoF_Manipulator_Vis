# 5-DoF manipulyator: kinematika va 3D vizualizatsiya

Agrar robot (issiqxonada pomidor terişi) uçun mölçallangan 5 erkinlik darajali manipulyatorning **to‘g‘ri** va **teskari** kinematikasi. Python va matplotlib: qiymat kiritiladi, manipulyator yangi holatga silliq o‘tadi, ruxsat etilgan çegaradan çiqilsa sabab yoziladi.

![Manipulyator vizualizatsiyasi (dastlabki variant)](images/manipulator-screenshot.png)

## Fayllar

| Fayl | Vazifasi |
|---|---|
| `forward.py` | To‘g‘ri kinematika: `α, β, γ, h_CB, OA` beriladi, nuqtalar (A…E) va uçdagi birlik vektor `n` hisoblanadi |
| `inverce.py` | Teskari kinematika: uç nuqta `E(x, y, z)` va yönalış vektori `n` beriladi, burçaklar va balandlik topiladi |
| `manipulator_formulas.md` | Ikkala hisobning formulalari va çegaralari |
| `test-1-manipulator.py`, `test-2-manipulator.py`, `test.py` | Dastlabki variantlar; tajriba va tarix uçun saqlangan |

Hisoblar `Fraction` bilan aniq bajariladi, kasr ko‘rinishidagi kiritiş (`1/3`) ham qabul qilinadi.

## Ishga tuşirish

```bash
pip install numpy matplotlib
python forward.py   # to‘g‘ri kinematika
python inverce.py   # teskari kinematika
```

## Modeldagi o‘zgaruvçilar

| Belgi | Ma’nosi |
|---|---|
| `α` | Z o‘qi atrofida asosiy burçak |
| `β` | Vertikal tekislikdagi egiliş burçagi |
| `γ` | Oxirgi bo‘g‘inning orientatsiya burçagi |
| `h_CB` | Vertikal ko‘tariliş (prizmatik harakat) |
| `OA` | Gorizontal siljiş (prizmatik harakat) |
| `L`, `h_DC` | Bo‘g‘in uzunliklari, ikkalasi 30 sm |

Hozirgi kodda qabul qilingan çegaralar: `h_CB` 30–57 sm, `β` 27–120°, `γ` −60–120°, tirsak burçagi 30–160°. Bular **faqat şu manipulyatorning** o‘lçamlari: boşqa mexanika uçun `L`, `h_DC` va çegaralarni özgartiriş şart.

## Formulalar (to‘g‘ri kinematika, uç nuqta E)

```
E_x = OA + L · (cos α · cos β − cos α · cos(γ + β))
E_y =      L · (sin α · cos β − sin α · cos(γ + β))
E_z =      L · (sin β − sin(γ + β)) + h_CB
```

Teskari masalada `D = E − L·n` hisoblanadi, `β` ikki yeçimdan (`β₁`, `2π − β₁`) çegaraga to‘g‘ri kelgani tanlanadi. To‘liq yeçim `manipulator_formulas.md` da.

## Holat

Ish jarayonida. Oxirgi o‘zgariş (2026-aprel): to‘g‘ri va teskari kinematika alohida fayllarga ajratildi va haqiqiy çegaralarga moslaştirildi. Reja: traektoriya rejalaştiriş, to‘qnaşuvni aniqlaş. Manipulyatorning boşqaruv dasturi (STM32) alohida, yopiq repoda.

---

## In English

Forward (`forward.py`) and inverse (`inverce.py`) kinematics of a 5-DoF agricultural manipulator with an interactive 3D view in Python and matplotlib. Joint and travel limits are specific to one physical manipulator; change `L`, `h_DC` and the limits for your own hardware. Formulas are in `manipulator_formulas.md`. The earlier `test-*.py` files are kept as history.

## Litsenziya

Bu loyiha **Hippocratic License 3.0** (Copyleft va Military Activities modullari) hamda muallifning qö'şimça şartlari ostida beriladi: [`LICENSE`](LICENSE) (huquqiy kuçi inglizça matnda), özbekça tuşuntirma: [`LICENSE-uz.md`](LICENSE-uz.md).

Qisqaça: kod bepul va ochiq, lekin **qurol va mudofaa sanoatida, insonlar hayotiga xavf soluvçi tizimlarda, harom oziq-ovqat (spirtli içimlik, çöçqa, it, muşuk, eşak göşti va boşqalar) sanoatida hamda inson axloqi, ta'limi va tarbiyasiga ziyon yetkazuvçi sohalarda ishlatilmaydi.** Bu litsenziya ishlatiş sohasini çeklagani uçun «oçiq manba» (OSI) litsenziyasi emas.
