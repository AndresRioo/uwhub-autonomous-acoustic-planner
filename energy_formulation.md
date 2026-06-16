# Energy cost model $E_k$ for a UUV — Handout

**Challenge 03 — Autonomous Navigation for Passive Acoustic Detection**
Formulation of the maneuver-cost metric and physical derivation of the proportionality factors.

---

## 1. Purpose

We want a metric that, given a navigation strategy and the sequence of vehicle movements, returns the **total energy spent** along the trajectory. The metric is designed to enter the Phase-2 decision step (`decision_step_s = 60 s`) as the *maneuver cost* term in the trade-off against the *detection margin*.

The total energy is the sum of the per-decision-step contributions $k$:

$$E_{\text{tot}} = \sum_k E_k$$

where each $E_k$ collects three physical contributions: hydrodynamic forward motion, vertical trim (heave), and horizontal maneuvering (yaw).

---

## 2. Adopted form

$$\boxed{\,E_k = \Delta t \cdot k_{\text{prop}} \cdot v_k^{3} \;+\Delta t \; k_z \cdot |\Delta z_k| \;+\; k_\phi \cdot |\Delta \phi_k|\,}$$

with, at each step $k$:

| Symbol | Meaning | Units |
|---|---|---|
| $v_k$ | commanded forward speed | m/s |
| $\Delta z_k$ | depth change over the step | m |
| $\Delta \phi_k$ | heading change over the step | rad |
| $\Delta t$ | decision-step duration (= 60 s) | s |

The forward term is **cubic in $v$** and multiplied by $\Delta t$ (it is a power × time); the trim and maneuver terms are **linear in the displacement** accumulated over the step (they are work-per-maneuver, not powers). This choice favors numerical stability and ease of weighting over a fully cubic/quadratic form.

### Dimensional consistency

- $k_{\text{prop}} \cdot v^3 \cdot \Delta t$ → with $k_{\text{prop}}$ in $[\mathrm{W\,s^3/m^3}]$, the term is in **J** ✓
- $k_z \cdot |\Delta z|$ → with $|\Delta z|$ in [m], $k_z$ is an **energy per meter** $[\mathrm{J/m}]$
- $k_\phi \cdot |\Delta \phi|$ → with $|\Delta \phi|$ in [rad], $k_\phi$ is an **energy per angle** $[\mathrm{J/rad}]$

---

## 3. Physical derivation of the three contributions

### 3.1 Hydrodynamic forward motion (drag)

For a body advancing through a fluid at high Reynolds number (turbulent regime, typical of a UUV), the hydrodynamic resistance scales as the square of speed:

$$F_{\text{drag}} = \tfrac{1}{2}\,\rho\,C_d\,A\,v^{2}$$

The power required to overcome it is $P = F \cdot v$, hence the hydraulic propulsive power:

$$P_{\text{drag}} = \frac{\tfrac{1}{2}\,\rho\,C_d\,A\,v^{3}}{\eta_{\text{prop}}}$$

- $\rho$ ≈ 1025 kg/m³ (seawater)
- $C_d$ = dimensionless drag coefficient (~0.2–0.5 for torpedo-shaped hulls)
- $A$ = reference frontal area [m²]
- $\eta_{\text{prop}}$ = propulsive efficiency (~0.4–0.5)

*Check:* $[\mathrm{kg/m^3}]\cdot[\mathrm{m^2}]\cdot[\mathrm{m/s}]^3 = \mathrm{kg\,m^2/s^3} = \mathrm{W}$ ✓.

The $v^3$ dependence is why moving slowly is energetically decisive: **halving $v$ cuts drag power by a factor of 8**.

Multiplying power by $\Delta t$ yields the forward term of $E_k$, and by direct comparison:

$$\boxed{\,k_{\text{prop}} = \frac{\tfrac{1}{2}\,\rho\,C_d\,A}{\eta_{\text{prop}}}\,}$$

### 3.2 Vertical trim (heave)

Adopted model (hydrodynamic control, ~neutrally buoyant UUV): vertical motion is dominated by vertical drag, with the **same structure** as the forward term:

$$P_{\text{heave}} = \frac{\tfrac{1}{2}\,\rho\,C_{d,v}\,A_v\,|w|^{3}}{\eta_v}, \qquad w = \frac{dz}{dt}$$

where $C_{d,v}$ and $A_v$ are the vertical drag coefficient and reference area (the body moves "sideways," so $C_{d,v}$ is higher and the hydrodynamics worse). This term, cubic in $|w|$, is then **linearized** in $|\Delta z|$ to obtain $k_z$ (see §4.2).

> **Physical note (underwater).** If trim is not perfectly neutral, work against the net buoyancy force appears, $P_{\text{buoy}} = |F_{\text{net}}|\cdot|w|$ with $F_{\text{net}} = (m - \rho V)\,g$: in that case ascending and descending are **not symmetric**. For the baseline we use the symmetric form $\propto |w|^3$, always positive and homogeneous with the other terms.

### 3.3 Horizontal maneuvering (yaw)

A heading change requires applying a yaw moment and overcoming rotational resistance. The extra maneuver power scales with the square of the turn rate:

$$P_{\text{yaw}} = k_{\text{yaw}}\,\dot{\psi}^{2}, \qquad \dot{\psi} = \frac{\Delta \phi}{\Delta t}$$

where $k_{\text{yaw}}$ $[\mathrm{J\,s}]$ groups the effective moment of inertia $I_{zz}$ and the hydrodynamic rotational damping. A richer form capturing the coupling with forward speed is $P_{\text{yaw}} = k_{\text{yaw}}\,\dot{\psi}^2\,(1+\beta v^2)$; for the baseline we use the pure quadratic form. This term is likewise **linearized** in $|\Delta \phi|$ to obtain $k_\phi$ (see §4.3).

---

## 4. Numerical evaluation of the proportionality factors

### Assumed hull parameters (REMUS class)

The hull parameters are not provided by the brief. We assume values typical of a man-portable AUV of the **REMUS class** (e.g. REMUS 100: torpedo-shaped body, ~0.19 m diameter, ~1.6 m length, ~30 kg mass, 0.3–2.5 m/s speed), **consistent with the brief's `UUV_REF`**. The assumption is stated explicitly, as allowed by the document's note.

| Parameter | Value | Notes |
|---|---|---|
| $\rho$ | 1025 kg/m³ | seawater |
| $C_d$ | 0.30 | torpedo-shaped hull |
| $A$ | 0.0285 m² | $\pi d^2/4$, $d=0.19$ m |
| $\eta_{\text{prop}}$ | 0.45 | propulsive efficiency |
| $C_{d,v}$ | 0.90 | vertical drag (sideways motion) |
| $A_v$ | 0.05 m² | effective lateral area |
| $\eta_v$ | 0.40 | vertical-control efficiency |
| $I_{zz}$ | ~6.4 kg·m² | $\tfrac{1}{12}mL^2$, $m=30$, $L=1.6$ |
| $k_{\text{yaw}}$ | ~8 J·s | $I_{zz}$ + rotational damping |

Constraints from the brief: `max_depth_rate` $w_{\max}=0.25$ m/s, `max_turn_rate` $\dot{\psi}_{\max}=3°/\mathrm{s}=0.0524$ rad/s, $\Delta t = 60$ s.

### 4.1 Forward constant $k_{\text{prop}}$

$$k_{\text{prop}} = \frac{0.5 \cdot 1025 \cdot 0.30 \cdot 0.0285}{0.45} = \frac{4.38}{0.45} \approx 9.7\ \mathrm{W\,s^3/m^3}$$

*Sanity check* at $v=1.2$ m/s (SC1), $\Delta t=60$ s: $E = 60\cdot 9.7\cdot 1.2^3 \approx 1006$ J/step (~17 W hydraulic), plausible for a small UUV. ✓

### 4.2 Vertical trim constant $k_z$

Maximum vertical displacement per step: $|\Delta z|_{\max} = w_{\max}\,\Delta t = 0.25 \cdot 60 = 15$ m.

Physical heave energy at $w_{\max}$:

$$E_{\text{heave}} = \frac{0.5 \cdot 1025 \cdot 0.9 \cdot 0.05 \cdot 0.25^3}{0.4}\cdot 60 \approx 54\ \mathrm{J}$$

Imposing $k_z\cdot|\Delta z|_{\max} = E_{\text{heave}}$:

$$k_z = \frac{54}{15} \approx 3.6\ \mathrm{J/m}$$

### 4.3 Horizontal maneuver constant $k_\phi$

Maximum angular displacement per step: $|\Delta \phi|_{\max} = \dot{\psi}_{\max}\,\Delta t = \pi$ rad (180°).

Physical yaw energy at $\dot{\psi}_{\max}$:

$$E_{\text{yaw}} = k_{\text{yaw}}\,\dot{\psi}_{\max}^2\,\Delta t = 8 \cdot 0.0524^2 \cdot 60 \approx 1.32\ \mathrm{J}$$

Imposing $k_\phi\cdot|\Delta \phi|_{\max} = E_{\text{yaw}}$:

$$k_\phi = \frac{1.32}{\pi} \approx 0.42\ \mathrm{J/rad}\quad(\approx 0.0073\ \mathrm{J/deg})$$

### Constants summary

| Constant | Value | Units | Origin |
|---|---|---|---|
| $k_{\text{prop}}$ | ≈ 9.7 | W·s³/m³ | $\tfrac{1}{2}\rho C_d A/\eta_{\text{prop}}$ |
| $k_z$ | ≈ 3.6 | J/m | linearization of heave $\propto|w|^3$ at $w_{\max}$ |
| $k_\phi$ | ≈ 0.42 | J/rad | linearization of yaw $\propto\dot{\psi}^2$ at $\dot{\psi}_{\max}$ |

---

## 5. Full worked example

Typical SC1 step: $v = 1.2$ m/s, descent of 10 m, turn of 30° (= 0.52 rad).

$$E_k = 60\cdot 9.7\cdot 1.2^3 + 3.6\cdot 10 + 0.42\cdot 0.52 \approx 1006 + 36 + 0.22 \approx 1042\ \mathrm{J}$$

---

## 6. Remark for Phase 2

The three contributions span **different orders of magnitude**: forward ~$10^3$ J, vertical ~$10^1$ J, turning ~$10^{-1}$ J. If $E_k$ is used in real physical Joules, the algorithm sees almost exclusively the propulsion cost ($\propto v^3$) and effectively ignores maneuvering and trim. Two options:

1. **Real Joules** — the algorithm gives absolute priority to "go slow" (physically correct: cruise always dominates in a real UUV).
2. **Rebalanced weights** — $k_z$ and $k_\phi$ are raised artificially so that depth and maneuvering also enter the trade-off with the detection margin.

---

## 7. Limits and stated assumptions

- The values of $C_d$, $A$, $I_{zz}$, $k_{\text{yaw}}$, $C_{d,v}$, $A_v$ are **not provided by the brief** and are assumed from a REMUS-class UUV, consistent with `UUV_REF`. They must be stated explicitly (the brief allows it: *"rationale clearly stated"*).
- The linearization of heave and yaw is calibrated on the per-step maximum rates; for movements well below the maximum, the linear cost slightly overestimates relative to the cubic/quadratic model.
- The model neglects: yaw–forward coupling ($\beta$), buoyancy asymmetry ($F_{\text{net}}$), acceleration transients. All are absorbed into the effective constants.