# Algoritmo Fase 2 — Detection-driven maneuvering

Ti propongo un approccio **analitico/greedy con look-ahead** (model predictive control semplificato), che sfrutta la conoscenza completa della traiettoria target. È il giusto compromesso per un hackathon: spiegabile, deterministico, e dimostrabilmente ottimo rispetto al trade-off richiesto.

## 1. Struttura del problema

La chiave è che **tutto è noto in anticipo**: la traiettoria del target è rettilinea e a velocità costante, quindi per ogni decision step $k$ (ogni 60 s, fino a $t=1800$ s) conosci esattamente $(x_t^k, y_t^k, z_t)$. Il tuo stato di controllo è $(x_u, y_u, z_u, v, \psi)$ e devi scegliere a ogni step le tre azioni: **course, speed, depth**.

Il DM dipende dalle tue scelte solo attraverso due quantità:

$$DM_k = SL - \underbrace{[20\log_{10}(R_m) + \alpha R_{km} + P_{svp}(z_u) + P_{bathy}]}_{TL} - \underbrace{10\log_{10}(10^{NL_{env}/10}+10^{NL_{self}(v)/10})}_{NL} + AG - DT$$

Le **leve di controllo sul DM** sono separabili:

| Leva | Effetto sul DM | Termine controllato |
|---|---|---|
| **Profondità $z_u$** | sceglie $P_{svp}$ (penalità duct) + componente verticale del range | $P_{svp}(z_u)$ |
| **Posizione $(x_u,y_u)$** | controlla il range orizzontale → $TL$ geometrico | $20\log_{10} R + \alpha R$ |
| **Velocità $v$** | controlla self-noise → $NL$ | $NL_{self}=a+bv^2$ |

Questa **separabilità** è ciò che rende il problema risolvibile analiticamente, quasi termine per termine.

## 2. Le tre decisioni, disaccoppiate

### 2.1 Profondità → ottimizzazione statica (quasi a costo nullo)

$P_{svp}$ è una funzione a gradini della profondità (favorable / adjacent / outside, con penalità 0/4/8 dB). La profondità ottima è **sempre dentro la finestra favorevole** dello scenario:

- SC1 (S1): $z_u \in [30,60]$ → target a 40 m, perfetto
- SC2 (S2 surface duct): $z_u \in [10,25]$
- SC3 (S3 thermocline): $z_u \in [100,140]$
- SC4 (S4 deep min): $z_u \in [80,120]$

Poiché $z_t$ è costante, il $z_u^*$ ottimo è **fisso per tutta la Fase 2**: scegli l'estremo della finestra favorevole più vicino a $z_t$ (riduce anche la componente verticale del range). Una volta raggiunto, $\Delta z_k = 0$ → **costo verticale nullo** per il resto della missione. Questa è la prima vittoria gratuita.

Guadagno tipico: passare da outside (−8) a favorable (0) = **+8 dB di DM** a costo di un singolo transitorio di heave (~36 J su 15 m).

### 2.2 Velocità → trade-off self-noise vs inseguimento

Qui c'è la tensione centrale. La velocità entra in **tre punti**:
- $NL_{self}=a+bv^2$ → andare piano *riduce il rumore* e migliora il DM
- $k_{prop} v^3 \Delta t$ → andare piano *riduce drasticamente* il costo energia (cubico!)
- ma serve $v$ per **chiudere/mantenere** il range con un target più veloce

Definisci la **velocità silenziosa di riferimento** `quiet_speed_ref = 0.5 m/s`. Sotto questa, il self-noise è trascurabile vs $NL_{env}$. La regola:

> **Muoviti alla minima velocità necessaria per geometria**, non di più. Se la geometria non richiede di chiudere range, vai a $v=v_{min}$ o comunque $\le v_{quiet}$.

### 2.3 Course → geometria di intercettazione/pedinamento

Questa è la decisione che conta davvero per il tempo di contatto. Vediamo la dinamica.

## 3. Il cuore: geometria del contatto con target più veloce

Il target va a 3.5–4.5 m/s, tu al massimo a 2.5 m/s. **Non puoi inseguirlo**: se ti metti dietro, ti stacca. La domanda corretta non è "come lo inseguo" ma **"come massimizzo la finestra temporale in cui $R$ resta sotto la soglia di detection"**.

### 3.1 Range di detection critico

Trova il range massimo $R^*$ a cui $DM=0$, alla profondità ottima e a velocità silenziosa. Da $DM_k \ge 0$:

$$20\log_{10}(R_m^*) + \alpha R_{km}^* = SL - NL + AG - DT - P_{svp}^* - P_{bathy}$$

Risolvi numericamente per $R^*$ (è monotona in $R$, quindi bisezione in 4–5 iterazioni). $R^*$ è il **raggio della "bolla" di detection**. Finché il target è dentro, sei in contatto.

### 3.2 Massimizzare la corda

Il target attraversa la tua bolla lungo una retta. Il tempo di contatto è proporzionale alla **lunghezza della corda** che la traiettoria target taglia nella bolla di raggio $R^*$ centrata su di te. Quindi:

> Posizionati in modo che la retta-target passi il più **vicino possibile al tuo punto** (minimizzi la distanza perpendicolare $d_\perp$), massimizzando la corda $L = 2\sqrt{(R^*)^2 - d_\perp^2}$, e fallo nel punto in cui il target è ancora *in arrivo*, non già passato.

Questo è il principio guida analitico. Operativamente, a ogni step calcoli il **punto di massimo avvicinamento futuro** (CPA — closest point of approach) della retta target e ti muovi verso un punto di intercetto su quella retta.

### 3.3 Punto di intercetto ottimo (analitico)

Dato il target in $\mathbf{p}_t(t)=\mathbf{p}_t^0 + \mathbf{v}_t\, t$ e tu in $\mathbf{p}_u$ con velocità max $v_u^{max}$, cerca il tempo di intercetto $\tau$ minimo tale che tu possa raggiungere il punto $\mathbf{p}_t(\tau)$:

$$\|\mathbf{p}_t^0 + \mathbf{v}_t\,\tau - \mathbf{p}_u\| = v_u^{max}\,\tau$$

È una **quadratica in $\tau$** (interception equation classica):

$$(\|\mathbf{v}_t\|^2 - (v_u^{max})^2)\tau^2 + 2(\mathbf{v}_t\cdot\Delta\mathbf{p})\tau + \|\Delta\mathbf{p}\|^2 = 0,\quad \Delta\mathbf{p}=\mathbf{p}_t^0-\mathbf{p}_u$$

Poiché $v_t > v_u$, il coefficiente di $\tau^2$ è **positivo**: l'intercetto puro spesso non esiste o è lontanissimo. Questo conferma analiticamente che **non devi intercettare**, devi **anticipare il CPA**: punta verso il punto della retta target dove la perpendicolare da te tocca, "tagliando" verso l'avvicinamento.

### 3.4 Heading di lead

L'heading ottimo è quello che ti porta verso il **punto futuro della traiettoria target dove arriverai contemporaneamente al target o appena prima**, scegliendo $\tau$ per minimizzare $d_\perp$ residua. In pratica: muoviti perpendicolarmente alla retta target verso di essa (per ridurre $d_\perp$) con una componente lungo il moto del target (per "accompagnarlo" e allungare la corda). Il blend ottimale dipende da quanto sei già vicino alla retta.

## 4. Algoritmo finale (greedy con look-ahead a 1 step + tie-break energetico)

A ogni decision step $k$, tra i candidati ammissibili, scegli quello che massimizza una funzione obiettivo che fonde DM, contatto e costo:

```
INIZIALIZZAZIONE (a fine Fase 1):
  z_u ← estremo finestra favorevole più vicino a z_t   # depth ottima fissa
  R* ← bisezione su DM(R)=0 @ (z_u*, v_quiet)           # raggio bolla

PER OGNI STEP k (60 s), finché t < 1800:
  # 1. Depth: mantieni z_u* (Δz=0). Solo transitorio iniziale se serve.

  # 2. Geometria nota: posizione target p_t(k), retta target nota
  d_perp ← distanza(p_u, retta_target)
  CPA_point ← proiezione di p_u sulla retta target, spostata avanti
              di un lead Δ = v_t * t_lead lungo v_t

  # 3. Genera candidati (heading, speed) ammissibili:
  #    heading ∈ {ψ_corrente ± fino a ψ_max·Δt}, discretizzato (es. 7 valori)
  #    speed   ∈ {v_min, v_quiet, ..., v_max}, discretizzato (es. 5 valori)
  PER OGNI candidato (ψ, v):
     p_u_next ← propaga UUV
     DM_next  ← calcola DM(p_u_next, z_u*, v, target@k+1)
     E_k      ← Δt·k_prop·v³ + k_z·|Δz| + k_φ·|Δψ|      # da energy_formulation

     # Funzione obiettivo (lessicografica / pesata):
     score ← w_DM · max(0, DM_next - DM_target)          # margine sopra soglia
           + w_contact · 1[DM_next ≥ 0]                   # premia contatto
           - w_R · R_next                                 # avvicinamento
           - w_E · E_k                                    # costo manovra

  scegli candidato con score massimo
  applica, avanza
```

### 4.1 Gestione del trade-off energetico

Come nota la §6 del tuo handout, i tre termini di $E_k$ hanno ordini di grandezza diversi ($10^3/10^1/10^{-1}$ J). Suggerisco la **strategia a priorità lessicografica**, più pulita dei pesi artificiali:

1. **Vincolo duro DM**: scarta candidati con $DM_{next} < DM_{margin}$ (es. margine di sicurezza 2–3 dB) se ne esiste almeno uno che lo soddisfa.
2. **Tra i sopravvissuti**, massimizza tempo di contatto residuo stimato (corda residua nella bolla).
3. **A parità sostanziale** (entro ε), scegli il **minimo $E_k$** — che, dato il $v^3$, significa quasi sempre *la velocità più bassa che mantiene la geometria*.

Questo realizza esattamente l'obiettivo del brief: *"maximize time in contact and DM while minimizing maneuver cost"*, senza dover sintonizzare pesi eterogenei.

### 4.2 La regola della velocità (analitica)

Dato che $v$ ha effetto sul DM solo via $NL_{self}=a+bv^2$, e che il costo è $\propto v^3$, la **velocità ottima istantanea** quando non serve chiudere range è:

$$v^* = \min\left(v_{quiet},\ v_{min}\right) \text{ — vai lentissimo, sei silenzioso ed economico}$$

Aumenti $v$ **solo** quando la geometria lo impone (target che entra/esce dalla bolla e $d_\perp$ riducibile avvicinandoti). Anche allora, usa la $v$ **minima** che raggiunge il CPA in tempo: risolvi $\|p_{CPA}-p_u\| = v\,\Delta t_{disponibile}$ per la $v$ minima necessaria, mai $v_{max}$ di default.

## 5. Fasi tattiche della missione (ciclo di vita del contatto)

Data la fisica (target più veloce), il contatto ha tre fasi naturali:

**Fase A — Approccio (target in arrivo):** muoviti per ridurre $d_\perp$ verso la retta target, anticipando. Qui può valere la pena spendere energia ($v$ alta) per posizionarti bene prima che il target arrivi al CPA, perché ripaga in tempo di contatto.

**Fase B — Accompagnamento (target dentro la bolla):** $v=v_{quiet}$, vira per tenere $R$ minimo, massimizza DM. Costo quasi nullo. Questa è la fase da allungare il più possibile.

**Fase C — Distacco (target esce):** il target ti stacca inevitabilmente. **Non inseguire** (spreco di energia $v^3$ senza guadagno di contatto). Riduci a $v_{min}$, registra fine contatto. Eventualmente riposizionati se la traiettoria rientrasse (non è il caso con tracce rettilinee — il contatto è monotono dopo il CPA).

Il riconoscimento di Fase C è importante: lì l'algoritmo greedy ingenuo sprecherebbe energia inseguendo. Il vincolo lessicografico (se nessun candidato dà $DM\ge0$, allora minimizza $E_k$) lo gestisce automaticamente.

## 6. Baseline di confronto

Il brief chiede il confronto con un baseline non-adattivo. Usa: **profondità fissa iniziale, heading e velocità iniziali costanti** ($v_0$, $\psi_0$). Il tuo algoritmo dovrebbe battere il baseline su (a) tempo di contatto, (b) DM medio post-detection, (c) costo energia — proprio perché va piano in Fase B invece di tenere $v_0=1.0$–$1.3$ m/s costante.

---

## Nota su cosa formalizzare ora

Tre quantità che vale la pena pre-calcolare analiticamente prima di scrivere codice, perché valgono per tutta la missione e ti danno il "frame" della soluzione:

1. **$z_u^*$ per ogni scenario** (banale, tabella sopra)
2. **$R^*$ per ogni scenario** (bisezione su $DM(R)=0$) — ti dice la dimensione della bolla, quindi quanto contatto è fisicamente possibile
3. **CPA geometrico** target↔posizione di fine Fase 1 — ti dice se sei già ben posizionato o devi spendere energia per avvicinarti

Vuoi che proceda a **calcolare $R^*$ per i quattro scenari** (così vedi subito quale ha la bolla più grande e quanto tempo di contatto è realisticamente ottenibile), oppure preferisci che scriva direttamente l'**implementazione Python** dell'algoritmo con la struttura greedy+lookahead sopra?