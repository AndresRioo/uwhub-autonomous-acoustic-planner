**UNDERWATER AUTONOMY HACKATHON** 

**CHALLENGE STATEMENT 03** 

**Autonomous Navigation for Better Passive Acoustic Detection** 

Use simple acoustic models and four predefined environmental scenarios to decide how a UUV should  change depth first, and then maneuver, in order to improve passive target detection. **Problem** 

A passive acoustic sensor on board a UUV does not perform equally well in all conditions. Detection  depends on vehicle depth, range to target, self-noise, bathymetry along the direction of interest, and sound  propagation under different sound-speed profiles. The challenge is to decide how the UUV should act, first  to obtain the first detection, and then to maintain and improve acoustic contact. 

**Mission logic** 

− Phase 1 \- Initial acquisition: the UUV keeps its initial horizontal position and may change depth only.  The goal is to obtain the first passive detection. 

− Phase 2 \- Detection-driven maneuvering: after first detection, the UUV may change course, speed,  and depth over time to maintain contact, improve detection margin, and when beneficial reduce target  range. 

**What teams must build** 

Teams must develop one autonomous navigation algorithm, applied consistently across four predefined  scenarios only: two low-frequency cases at 500 Hz and two high-frequency cases at 15 kHz. The algorithm receives the target track, UUV initial state, bathymetric transect, sound-speed profile, band  parameters, and UUV constraints, and outputs course, speed, and depth decisions over time. **Key assumptions** 

− Target motion is provided. Participants do not need to solve target tracking. 

− Target depth is constant within each scenario. 

− Each scenario uses one fixed sound-speed profile and one predefined bathymetric transect along the  direction of interest. 

− Bathymetry may vary along the transect; cross-track environmental variation is neglected. − A target is considered in contact when Detection Margin is non-negative for one decision step. 

**Base equations** 

− Detection Margin: DM \= target\_SL \- TL \- NL \+ AG \- DT 

− Self-noise level: NL\_self \= self\_noise\_a \+ self\_noise\_b \* v^2

− Noise level: NL \= 10\*log10(10^(NL\_env/10) \+ 10^(NL\_self/10))

− Range: R\_km \= sqrt((x\_t \- x\_u)^2 \+ (y\_t \- y\_u)^2 \+ ((z\_t \- z\_u)/1000)^2) 

− Simplified transmission loss: TL \= 20\*log10(max(R\_m,1)) \+ alpha\*R\_km \+ P\_svp \+ P\_bathy **Suggested output** 

• Time to first detection 

• Depth selected for first detection 

• Course, speed, and depth history after first detection  
• Detection margin over time 

• Contact time and post-detection average detection margin • Comparison against a simple non-adaptive baseline  
**Definitive data to provide** 

**1\. Band parameters** 

| band\_ id | frequenc y\_hz | descript ion | target\_SL\_dB | AG\_ dB | DT\_ dB | alpha\_dB\_per\_km | NL\_env \_dB | self\_noise\_a\_dB | self\_noise\_b\_dB\_per\_mps2 |
| ----- | ----- | ----- | :---- | ----- | ----- | :---- | ----- | :---- | :---- |
| LF500  | 500  | Low  frequenc  y   passive   detectio  n   referenc  e band | 165  | 8  | 3  | 0.03  | 58  | 48  | 2.5 |
| HF150 00 | 15000  | High  frequenc  y   passive   detectio  n   referenc  e band | 150  | 5  | 6  | 1.5  | 46  | 50  | 4.0 |

**2\. UUV common constraints** 

| uuv\_id  | speed\_min\_mps | speed\_max\_mps | depth\_mi n\_m | depth\_ma x\_m | max\_depth\_rate\_mps | max\_turn\_rate\_degps | quiet\_speed\_ref\_mps |
| ----- | :---- | :---- | :---- | ----- | :---- | :---- | :---- |
| UUV\_R EF | 0.3  | 2.5  | 10  | 180  | 0.25  | 3.0  | 0.5 |

**3\. Scenario table**

| scen ario\_  id | scenar io\_na  me | bathymetry\_id | svp\_id  | ban d\_i  d | track\_id  | uuv\_ x0\_k  m | uuv\_ y0\_k  m | uuv\_d epth0\_  m | uuv\_sp eed0\_m  ps | uuv\_hea ding0\_d  eg |
| ----- | ----- | :---- | :---- | ----- | :---- | ----- | ----- | ----- | ----- | ----- |
| SC1  | Hormu z-like /  LF /  weak   gradien  t | B1\_HORMUZ\_TRANSECT | S1\_WEAK\_GRADIENT\_HORMUZ | LF5 00 | T1\_HORMUZ\_EASTBOUND\_500 | 0  | \-2  | 40  | 1.2  | 90 |
| SC2  | Hormu z-like /  HF /  surface   duct | B1\_HORMUZ\_TRANSECT | S2\_SURFACE\_DUCT\_HORMUZ | HF1 500  0 | T2\_HORMUZ\_SOUTHEAST\_15K | 1  | 3  | 25  | 1.0  | 110 |
| SC3  | Makass ar-like /  LF /  strong   thermo  cline | B2\_MAKASSAR\_TRANSE CT | S3\_STRONG\_THERMOCLINE\_MAKASS AR | LF5 00 | T3\_MAKASSAR\_NORTHBOUND\_ 500 | 10  | \-35  | 60  | 1.3  | 0 |
| SC4  | Makass ar-like /  HF /  deep   minimu  m | B2\_MAKASSAR\_TRANSE CT | S4\_DEEP\_MINIMUM\_MAKASSAR | HF1 500  0 | T4\_MAKASSAR\_NORTHEAST\_15 K | \-18  | \-28  | 110  | 1.1  | 45 |

**4\. Target tracks** 

All tracks are straight-line and constant-speed. Coordinates are in kilometers. Heading convention: 0°  north, 90° east. Position update per time step: x(t+Δt)=x(t)+v\*sin(heading)\*Δt/1000,  y(t+Δt)=y(t)+v\*cos(heading)\*Δt/1000. 

| track\_id  | bathymetry\_id  | target\_x 0\_km | target\_y 0\_km | target\_heading\_deg | target\_speed\_mps | target\_de pth\_m | notes |
| :---- | :---- | ----- | ----- | :---- | :---- | :---- | ----- |
| T1\_HORMUZ\_EASTBOUND\_500 | B1\_HORMUZ\_TRANSECT | \-20  | 0  | 90  | 4.0  | 40  | Target  depth   fixed.   Eastbo  und   shallow  track. |
| T2\_HORMUZ\_SOUTHEAST\_15K | B1\_HORMUZ\_TRANSECT | \-15  | 8  | 120  | 3.5  | 25  | Target  depth   fixed.   Southe  ast   track in  shallow  ducting   case. |
| T3\_MAKASSAR\_NORTHBOUND\_500 | B2\_MAKASSAR\_TRANSECT | 10  | \-10  | 0  | 4.5  | 120  | Target  depth   fixed.   Northb  ound   deep  channe  l track. |
| T4\_MAKASSAR\_NORTHEAST\_15K | B2\_MAKASSAR\_TRANSECT | \-25  | \-35  | 45  | 3.8  | 80  | Target  depth   fixed.   Northe  ast   deep  minimu  m case. |

**5\. SVP profiles** 

Depth in meters. Sound speed in m/s. 

| depth \_m | S1\_WEAK\_GRADIENT\_HORMUZ | S2\_SURFACE\_DUCT\_HORMUZ | S3\_STRONG\_THERMOCLINE\_MAKASSAR | S4\_DEEP\_MINIMUM\_MAKASSAR |
| ----- | :---- | :---- | :---- | :---- |
| 0  | 1534  | 1536  | 1533  | 1534 |
| 25  | 1532  | 1537  | 1528  | 1531 |
| 50  | 1530  | 1536  | 1522  | 1528 |
| 75  | 1529  | 1533  | 1516  | 1524 |
| 100  | 1528  | 1529  | 1512  | 1520 |
| 150  | 1527  | 1526  | 1510  | 1514 |
| 200  | 1526  | 1524  | 1511  | 1511 |
| 250  | 1525  | 1523  | 1513  | 1512 |

**6\. SVP guidance for simplified modelling**

| svp\_id  | favorable\_depth\_min\_m | favorable\_depth\_max\_m | adjacent\_penalty\_dB | outside\_penalty\_dB | interpreta tion |
| :---- | :---- | :---- | :---- | :---- | ----- |
| S1\_WEAK\_GRADIENT\_HORMUZ | 30  | 60  | 4  | 8  | Weak  gradient.   Best   results   usually  |

|  |  |  |  |  | when  receiver   depth   stays near  target   depth in  mid-  shallow   layer. |
| ----- | :---- | :---- | :---- | :---- | ----- |
| S2\_SURFACE\_DUCT\_HORMUZ  | 10  | 25 | 4 | 8  | Surface  duct. Best  results   usually   when   receiver   remains   inside   shallow   duct. |
| S3\_STRONG\_THERMOCLINE\_MAKASSAR | 100  | 140 | 4 | 8  | Strong  thermoclin  e. Best  results   usually   below   thermoclin  e and  closer to  target   depth. |
| S4\_DEEP\_MINIMUM\_MAKASSA R | 80  | 120 | 4 | 8  | Deep  minimum.   Best   results   usually   around   deep-  minimum   receiver   depths. |

**7\. Bathymetric transects** 

Distance is measured along the direction of interest. Water depth between listed points may be linearly  interpolated. 

| bathymetry\_id  | description  | distance\_km  | water\_depth\_m |
| ----- | :---- | ----- | ----- |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 0  | 65 |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 10  | 85 |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 20  | 60 |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 30  | 95 |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 40  | 70 |
| B1\_HORMUZ\_TRANSECT  | Hormuz-like variable shallow transect | 50  | 110 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 0  | 300 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 20  | 450 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 40  | 650 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 60  | 900 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 80  | 780 |
| B2\_MAKASSAR\_TRANSECT  | Makassar-like deep channel transect | 100  | 520 |

**8\. Scoring and evaluation guidance** 

| parameter  | value |
| :---- | :---- |
| first\_detection\_rule  | Detection declared when DetectionMargin \>= 0 for one decision step |
| phase1\_rule  | In Phase 1 the UUV keeps x and y fixed and may change depth only |
| phase2\_rule  | After first detection the UUV may change course, speed and depth |
| mission\_time\_s  | 1800 |
| decision\_step\_s  | 60 |
| phase1\_max\_time\_s  | 600 |
| objective\_guidance  | Maximize time in contact and post-detection detection margin while minimizing target range and maneuver cost |

If the provided CSV or Excel data are incomplete, inconsistent, or not fully suitable for the intended  challenge execution, they may be adjusted, completed, or simplified where necessary, as long as  the rationale for each change is clearly stated. 

**Critical review: what still matters** 

• A reference baseline script should be supplied, otherwise teams may interpret the baseline differently. • A scoring script should be supplied, otherwise teams may optimize different internal objectives. • All CSV files should use decimal dots, not commas. 

• The coordinate system and heading convention must be written explicitly in the brief. • The exact rule for using bathymetry along the source-receiver path should be stated once and only  once. 

• The challenge is intentionally simplified: no collision avoidance, no classification, no full 3D propagation  field, no target depth changes.
