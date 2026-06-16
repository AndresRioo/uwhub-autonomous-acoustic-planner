import numpy as np


def compute_range_km(
    x_u,
    y_u,
    z_u,
    x_t,
    y_t,
    z_t,
):
    """
    Compute the 3D source-receiver separation.

    Parameters
    ----------
    x_u, y_u : float
        UUV horizontal position [km].
    z_u : float
        UUV depth [m].
    x_t, y_t : float
        Target horizontal position [km].
    z_t : float
        Target depth [m].

    Returns
    -------
    float
        Source-receiver range [km]
    """

    R_km = np.sqrt(
        (x_t - x_u)**2 +
        (y_t - y_u)**2 +
        ((z_t - z_u) / 1000.0)**2
    )

    return R_km


def compute_noise_level(
    NL_env,
    self_noise_a,
    self_noise_b,
    quiet_speed_ref_mps,
    speed_mps,
):
    """
    Compute receiver noise level.

    Parameters
    ----------
    NL_env : float
        Environmental noise level [dB].
    self_noise_a : float
        Baseline self-noise coefficient [dB].
    self_noise_b : float
        Speed-dependent self-noise coefficient [dB/(m/s)^2].
    quiet_speed_ref_mps : float
        Speed threshold below which only baseline self-noise is considered [m/s].
    speed_mps : float
        Current UUV speed [m/s].

    Returns
    -------
    float
        Total receiver noise level [dB].

    NL_self(v) = self_noise_a + self_noise_b * v²

    NL =
    10*log10(  10^(NL_env/10) + 10^(NL_self/10)
    )
    """

    if speed_mps <= quiet_speed_ref_mps:
        NL_self = self_noise_a
    else:
        NL_self = (
            self_noise_a
            + self_noise_b * speed_mps**2
        )

    NL = 10.0 * np.log10(
        10.0 ** (NL_env / 10.0)
        +
        10.0 ** (NL_self / 10.0)
    )

    return NL


def compute_transmission_loss(
    R_km,
    alpha,
    P_svp=0,
    P_bathy=0,
):
    """
    Compute acoustic transmission loss.

    Parameters
    ----------
    R_km : float
        Source-receiver range [km].
    alpha : float
        Absorption coefficient [dB/km].
    P_svp : float, optional
        Sound-speed profile penalty [dB].
    P_bathy : float, optional
        Bathymetry penalty [dB].

    Returns
    -------
    float
        Transmission loss [dB].

    TL = 20*log10(max(R_m,1))
         + alpha*R_km
         + P_svp
         + P_bathy
    """

    R_m = R_km * 1000

    TL = (
        20 * np.log10(max(R_m, 1))
        + alpha * R_km
        + P_svp
        + P_bathy
    )

    return TL



def compute_detection_margin(
    target_SL,
    TL,
    NL,
    AG,
    DT,
):
    """
    Compute passive acoustic detection margin.

    Parameters
    ----------
    target_SL : float
        Target source level [dB].
    TL : float
        Transmission loss [dB].
    NL : float
        Receiver noise level [dB].
    AG : float
        Array gain [dB].
    DT : float
        Detection threshold [dB].

    Returns
    -------
    float
        Detection margin [dB].

    DM = target_SL - TL - NL + AG - DT
    """

    DM = (
        target_SL
        - TL
        - NL
        + AG
        - DT
    )

    return DM