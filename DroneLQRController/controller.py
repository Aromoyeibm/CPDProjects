wind_flag = True  # Enable wind disturbance

'''
Advanced Method: Linear Quadratic Regulator with Integral Action (LQR-I)

LQR definition:
    The Linear Quadratic Regulator (LQR) is an optimal control technique that
    computes the best state-feedback gain (K) for a linear system by minimizing a quadratic cost function (J).
    It balances performance (driving states to zero) and control effort (energy usage) using weighted matrices (Q) and (R) to ensure stability, often derived using Riccati equations.

System model:
    The drone accepts velocity commands, so position evolves each timestep as:
        position[k+1] = position[k] + velocity[k] * dt
    This is a discrete integrator -- position is the running sum of velocity.
    In state-space form with x = position error and u = velocity command:
       x[k+1] = A x[k] + B u[k]     where  A = I3,  B = dt * I3 [A is 3x3 identity, B is 3x3 diagonal with dt on the diagonal]
    A = I3 because the error carries forward unchanged without a command.
    B = dt*I3 because each velocity command shifts position by velocity * dt.

LQR cost function:
    The LQR finds the gain K that minimises the infinite-horizon cost:
       J = sum_k( x[k]^T*Q*x[k]  +  u[k]^T*R*u[k] )
    Q is the state cost matrix -- penalises remaining away from the target.
    R is the control cost matrix -- penalises large velocity commands.
    Raising Q relative to R makes the drone converge faster but more aggressively.
    The values Q = 18*I3 and R = 2.8*I3 were chosen after testing:
        R = 1 caused overshoot, R = 3 gave sluggish near-target response.

DARE (Discrete Algebraic Riccati Equation) solution:
    The optimal K is found by first solving the Discrete Algebraic Riccati Equation (DARE) for the cost-to-go matrix P:
       P = A^T*P*A  -  A^T*P*B (R + B^T*P*B)^-1 * B^T*P*A  +  Q
    then computing:
        K = (R + B^T*P*B)^-1 * B^T*P*A
    P and K are solved iteratively using only NumPy -- no scipy or control library is used.
    K is computed once at startup and cached.

Control law:
    At each timestep, the LQR control law computes the velocity command as:
        u = K*e  -  Kv*vel  +  Ki*integral(e)
    Note: standard LQR is written u = -K*x, where x is the full state.
    Here x is defined as the error (target - current), so the sign is
    absorbed into e and the law becomes u = K*e -- a positive error means
    the drone is behind the target, so a positive velocity is correct.
    where:
        K*e            : optimal proportional term from the DARE solution. Drives position error to zero.
        Kv*vel         : velocity damping. Suppresses overshoot. Equivalent to the D-term in PID.
        Ki*integral(e) : integral correction for wind rejection (LQR-I extension).

Wind rejection (LQR-I):
    A constant wind force produces a steady-state position offset that pure LQR cannot eliminate.
    Adding an integral term that accumulates error over time builds a bias command that cancels the
    wind offset, the same principle as the I-term in PID. Anti-windup clamping (INT_CLAMP) limits
    the accumulator so it cannot saturate during large transients. The integrator is also reset
    whenever the setpoint changes to prevent overshoot on arrival.

Coordinate frame:
    States arrive in the global (world) frame. Velocity commands are sent in the drone's yaw-body
    frame, rotated about Z by the current yaw angle. Pitch and roll do not rotate the command frame.
           vx_body =  cos(yaw) * vx_global + sin(yaw) * vy_global
           vy_body = -sin(yaw) * vx_global + cos(yaw) * vy_global
           vz_body =  vz_global   (altitude is frame-independent)
'''

import math
import numpy as np
import matplotlib
matplotlib.use('TkAgg')   # same backend as run.py's wind plot
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec

# ---------------------------------------------------------------------------
# Tuning parameters
# ---------------------------------------------------------------------------

Q = np.diag([18.0, 18.0, 18.0])   # state cost: position error [ex, ey, ez]
R = np.diag([ 2.8,  2.8,  2.8])   # control cost: velocity command [vx, vy, vz]

KV = 1.0                           # velocity damping gain

KI = np.diag([0.2, 0.2, 0.4])     # integral gains for wind rejection

INT_CLAMP = 0.5                    # m*s  anti-windup clamp

KP_YAW = 1.5
KD_YAW = 0.15

MAX_V   = 1.0    # m/s
MAX_YAW = 1.745  # rad/s (~100 deg/s)


# ---------------------------------------------------------------------------
# DARE solver -- NumPy only, no external control library
# ---------------------------------------------------------------------------

def _solve_dare(A, B, Q, R, max_iter=3000, tol=1e-10):
    """
    Solve the Discrete Algebraic Riccati Equation iteratively:
        P = A^T*P*A  -  A^T*P*B (R + B^T*P*B)^-1 * B^T*P*A  +  Q
    Returns the optimal feedback gain K = (R + B^T*P*B)^-1 B^T*P*A.
    Initialised at P = Q; converges when max change in P drops below tol.
    """
    P = Q.copy().astype(float)
    for _ in range(max_iter):
        BtP   = B.T @ P
        S     = R + BtP @ B
        K_cur = np.linalg.solve(S, BtP @ A)
        P_new = A.T @ P @ A - A.T @ P @ B @ K_cur + Q
        if np.max(np.abs(P_new - P)) < tol:
            P = P_new
            break
        P = P_new
    BtP = B.T @ P
    return np.linalg.solve(R + BtP @ B, BtP @ A)


# ---------------------------------------------------------------------------
# Controller state
# ---------------------------------------------------------------------------

_state = {
    'init':         False,
    'prev_pos':     np.zeros(3),
    'err_int':      np.zeros(3),
    'prev_yaw_err': 0.0,
    'K':            None,
    'cached_dt':    None,
    'prev_target':  None,
}


def _init_state():
    _state.update({
        'init':         True,
        'prev_pos':     np.zeros(3),
        'err_int':      np.zeros(3),
        'prev_yaw_err': 0.0,
        'K':            None,
        'cached_dt':    None,
        'prev_target':  None,
    })


# ---------------------------------------------------------------------------
# Live plot
# ---------------------------------------------------------------------------
# Shows three panels updating in real time as the drone flies:
#   Top    -- 3D position error (m) vs time
#   Middle -- per-axis position error (ex, ey, ez) vs time
#   Bottom -- velocity commands (vx, vy, vz) vs time
#
# The window updates every PLOT_UPDATE_EVERY controller calls to keep
# the simulation running smoothly (updating every single call is too slow).
# Increase this number if the simulator feels sluggish.
#
# TO REMOVE: delete the entire Live plot section (this block, _plot dict,
# _init_plot(), _update_plot()) and the two _update_plot() / _init_plot()
# calls inside controller().  Nothing else needs changing.

PLOT_UPDATE_EVERY = 10   # update plot every N controller calls
PLOT_MAX_POINTS   = 500  # rolling window -- keeps the plot fast

_plot = {
    'ready':    False,
    'fig':      None,
    'axes':     None,
    'lines':    None,
    'call_n':   0,
    # rolling data buffers
    't_buf':    [],
    'pe_buf':   [],   # scalar pos error
    'ex_buf':   [],
    'ey_buf':   [],
    'ez_buf':   [],
    'vx_buf':   [],
    'vy_buf':   [],
    'vz_buf':   [],
    'elapsed':  0.0,
    # target change markers
    'tgt_marks':      [],   # list of (t, label) for vertical lines
    'prev_tgt':       None,
    'notif_tgt':          None,
    'notif_wind':         None,
    'notif_tgt_count':    0,    # frames remaining for target notification
    'notif_wind_count':   0,    # frames remaining for wind notification
    'prev_wind':          None,
}


def _init_plot():
    """Create the live plot window."""
    plt.ion()
    fig = plt.figure(figsize=(8, 9))
    fig.canvas.manager.set_window_title('LQR Live Performance Monitor')
    gs = gridspec.GridSpec(3, 1, figure=fig, hspace=0.55)

    ax_pe  = fig.add_subplot(gs[0])   # scalar position error
    ax_xyz = fig.add_subplot(gs[1])   # per-axis errors
    ax_vel = fig.add_subplot(gs[2])   # velocity commands

    # -- Position error panel --
    ax_pe.set_title('3D Position Error', fontsize=10, fontweight='bold')
    ax_pe.set_ylabel('Error (m)', fontsize=9)
    ax_pe.set_xlabel('Time (s)', fontsize=9)
    ax_pe.set_ylim(0, 5)
    ax_pe.grid(True, alpha=0.3)
    ln_pe, = ax_pe.plot([], [], color='#1a1a2e', linewidth=1.4,
                        label='pos error')
    ax_pe.legend(fontsize=8, loc='upper right')

    # -- Per-axis error panel --
    ax_xyz.set_title('Per-Axis Position Error', fontsize=10, fontweight='bold')
    ax_xyz.set_ylabel('Error (m)', fontsize=9)
    ax_xyz.set_xlabel('Time (s)', fontsize=9)
    ax_xyz.set_ylim(-5, 5)
    ax_xyz.axhline(0, color='black', linewidth=0.5, alpha=0.4)
    ax_xyz.grid(True, alpha=0.3)
    ln_ex, = ax_xyz.plot([], [], color='steelblue',  linewidth=1.0, label='ex')
    ln_ey, = ax_xyz.plot([], [], color='darkorange', linewidth=1.0, label='ey')
    ln_ez, = ax_xyz.plot([], [], color='seagreen',   linewidth=1.0, label='ez')
    ax_xyz.legend(fontsize=8, loc='upper right')

    # -- Velocity commands panel --
    ax_vel.set_title('Velocity Commands (m/s)', fontsize=10, fontweight='bold')
    ax_vel.set_ylabel('m/s', fontsize=9)
    ax_vel.set_xlabel('Time (s)', fontsize=9)
    ax_vel.set_ylim(-1.2, 1.2)
    ax_vel.axhline( 1.0, color='crimson', linestyle=':', linewidth=0.8,
                    label='MAX_V (±1 m/s)')
    ax_vel.axhline(-1.0, color='crimson', linestyle=':', linewidth=0.8)
    ax_vel.axhline(0,    color='black',   linewidth=0.5, alpha=0.4)
    ax_vel.grid(True, alpha=0.3)
    ln_vx, = ax_vel.plot([], [], color='steelblue',  linewidth=1.0, label='vx')
    ln_vy, = ax_vel.plot([], [], color='darkorange', linewidth=1.0, label='vy')
    ln_vz, = ax_vel.plot([], [], color='seagreen',   linewidth=1.0, label='vz')

    # Legend placed below the velocity panel so it never overlaps the data
    ax_vel.legend(fontsize=8, loc='upper center',
                  bbox_to_anchor=(0.5, -0.22), ncol=4,
                  frameon=True, framealpha=0.95)

    # Two independent notification banners -- both can show simultaneously
    # Target notification: top-right corner
    notif_tgt = fig.text(0.98, 0.98, '', fontsize=10, fontweight='bold',
                         color='white', ha='right', va='top',
                         bbox=dict(boxstyle='round,pad=0.4', facecolor='#c0392b',
                                   edgecolor='none', alpha=0.0))
    # Wind notification: top-left corner
    notif_wind = fig.text(0.02, 0.98, '', fontsize=10, fontweight='bold',
                          color='white', ha='left', va='top',
                          bbox=dict(boxstyle='round,pad=0.4', facecolor='#c0392b',
                                    edgecolor='none', alpha=0.0))

    fig.tight_layout(rect=[0, 0.06, 1, 1])   # leave room for vel legend below
    fig.canvas.draw()
    plt.pause(0.001)

    _plot['fig']        = fig
    _plot['axes']       = (ax_pe, ax_xyz, ax_vel)
    _plot['lines']      = (ln_pe, ln_ex, ln_ey, ln_ez, ln_vx, ln_vy, ln_vz)
    _plot['notif_tgt']  = notif_tgt    # top-right: target change
    _plot['notif_wind'] = notif_wind   # top-left:  wind toggle
    _plot['notif_countdown'] = 0
    _plot['ready'] = True


def _update_plot(e, vx_out, vy_out, vz_out, dt, target_pos, wind_enabled):
    """Push new data into buffers and redraw the live plot."""
    _plot['elapsed'] += dt

    # Detect target change -- record marker and trigger target notification
    tgt_key = tuple(round(float(v), 2) for v in target_pos)
    if tgt_key != _plot['prev_tgt']:
        _plot['prev_tgt'] = tgt_key
        label = f"({target_pos[0]:.0f},{target_pos[1]:.0f},{target_pos[2]:.0f})"
        _plot['tgt_marks'].append((_plot['elapsed'], label))
        _plot['notif_tgt_count'] = 10

    # Detect wind state change -- trigger wind notification independently
    if _plot['prev_wind'] is not None and wind_enabled != _plot['prev_wind']:
        _plot['notif_wind_count'] = 2000
    _plot['prev_wind'] = wind_enabled

    # Append to rolling buffers
    T = _plot['elapsed']
    _plot['t_buf'].append(T)
    _plot['pe_buf'].append(float(np.linalg.norm(e)))
    _plot['ex_buf'].append(float(e[0]))
    _plot['ey_buf'].append(float(e[1]))
    _plot['ez_buf'].append(float(e[2]))
    _plot['vx_buf'].append(float(vx_out))
    _plot['vy_buf'].append(float(vy_out))
    _plot['vz_buf'].append(float(vz_out))

    # Trim to rolling window
    N = PLOT_MAX_POINTS
    if len(_plot['t_buf']) > N:
        _plot['t_buf']  = _plot['t_buf'][-N:]
        _plot['pe_buf'] = _plot['pe_buf'][-N:]
        _plot['ex_buf'] = _plot['ex_buf'][-N:]
        _plot['ey_buf'] = _plot['ey_buf'][-N:]
        _plot['ez_buf'] = _plot['ez_buf'][-N:]
        _plot['vx_buf'] = _plot['vx_buf'][-N:]
        _plot['vy_buf'] = _plot['vy_buf'][-N:]
        _plot['vz_buf'] = _plot['vz_buf'][-N:]

    _plot['call_n'] += 1
    if _plot['call_n'] % PLOT_UPDATE_EVERY != 0:
        return   # skip redraw this call

    t_data = _plot['t_buf']
    ax_pe, ax_xyz, ax_vel = _plot['axes']
    ln_pe, ln_ex, ln_ey, ln_ez, ln_vx, ln_vy, ln_vz = _plot['lines']

    # Update line data
    ln_pe.set_data(t_data, _plot['pe_buf'])
    ln_ex.set_data(t_data, _plot['ex_buf'])
    ln_ey.set_data(t_data, _plot['ey_buf'])
    ln_ez.set_data(t_data, _plot['ez_buf'])
    ln_vx.set_data(t_data, _plot['vx_buf'])
    ln_vy.set_data(t_data, _plot['vy_buf'])
    ln_vz.set_data(t_data, _plot['vz_buf'])

    # Auto-scale x axis
    t_min = t_data[0]
    t_max = max(t_data[-1], t_min + 1.0)
    for ax in _plot['axes']:
        ax.set_xlim(t_min, t_max)

    # Redraw target-change vertical lines and labels cleanly each frame.
    # Labels are placed in axes-fraction coordinates (outside the data area)
    # so they never overlap the error/command lines regardless of y-scale.
    for ax in _plot['axes']:
        for artist in list(ax.get_lines()) + list(ax.texts):
            if getattr(artist, '_is_tgt_marker', False):
                artist.remove()

    for t_mark, lbl in _plot['tgt_marks']:
        if t_min <= t_mark <= t_max:
            # Normalise t_mark to axes x-fraction for text placement
            x_frac = (t_mark - t_min) / max(t_max - t_min, 1e-6)
            for ax in _plot['axes']:
                vl = ax.axvline(t_mark, color='#c0392b', linestyle='--',
                                linewidth=0.9, alpha=0.7)
                vl._is_tgt_marker = True
            # Draw label only on top panel, in axes coordinates so it sits
            # just above the top of the plot area -- never on the data line
            txt = ax_pe.text(
                x_frac + 0.005, 1.01, lbl,
                transform=ax_pe.transAxes,
                fontsize=6.5, color='#c0392b',
                ha='left', va='bottom',
                rotation=90, clip_on=False
            )
            txt._is_tgt_marker = True

    # Auto-scale y for pos error panel
    pe_max = max(_plot['pe_buf']) if _plot['pe_buf'] else 5
    ax_pe.set_ylim(0, max(pe_max * 1.15, 0.5))

    # Target notification -- top-right, independent countdown
    notif_tgt = _plot['notif_tgt']
    if _plot['notif_tgt_count'] > 0:
        _plot['notif_tgt_count'] -= 1
        notif_tgt.set_text('New Target Set!')
        notif_tgt.get_bbox_patch().set_alpha(0.9)
        notif_tgt.set_alpha(1.0)
    else:
        notif_tgt.set_text('')
        notif_tgt.get_bbox_patch().set_alpha(0.0)
        notif_tgt.set_alpha(0.0)

    # Wind notification -- top-left, independent countdown
    notif_wind = _plot['notif_wind']
    if _plot['notif_wind_count'] > 0:
        _plot['notif_wind_count'] -= 1
        notif_wind.set_text('Wind ENABLED' if wind_enabled else 'Wind DISABLED')
        notif_wind.get_bbox_patch().set_alpha(0.9)
        notif_wind.set_alpha(1.0)
    else:
        notif_wind.set_text('')
        notif_wind.get_bbox_patch().set_alpha(0.0)
        notif_wind.set_alpha(0.0)

    _plot['fig'].canvas.draw_idle()
    _plot['fig'].canvas.flush_events()


# ---------------------------------------------------------------------------
# Controller entry point -- DO NOT MODIFY SIGNATURE OR RETURN FORMAT
# ---------------------------------------------------------------------------

def controller(state, target_pos, dt, wind_enabled=False):
    """
    LQR-I position and yaw controller for UAV stabilisation.

    Parameters:
        state        : [x, y, z, roll, pitch, yaw]  metres and radians, global frame
        target_pos   : (x, y, z, yaw)               metres and radians, global frame
        dt           : float  controller timestep (s)
        wind_enabled : bool   activates XY integral action for wind rejection

    Returns:
        (vx, vy, vz, yaw_rate) : velocity commands in the drone's yaw-body frame
    """
    if not _state['init']:
        _init_state()

    # Initialise live plot on first call
    if not _plot['ready']:
        try:
            _init_plot()
        except Exception:
            pass   # never let plot failure crash the controller

    px, py, pz, _roll, _pitch, yaw = state
    tx, ty, tz, tyaw = target_pos
    dt  = max(dt, 1e-4)
    pos = np.array([px, py, pz])

    # Reset integrator when the setpoint changes to prevent overshoot on arrival
    curr_tgt = (tx, ty, tz, tyaw)
    if _state['prev_target'] is not None and curr_tgt != _state['prev_target']:
        _state['err_int'] = np.zeros(3)
    _state['prev_target'] = curr_tgt

    # Velocity estimate from finite difference
    vel = (pos - _state['prev_pos']) / dt
    _state['prev_pos'] = pos.copy()

    # Position error in the global frame
    e = np.array([tx - px, ty - py, tz - pz])

    # Solve DARE once and cache; recompute only if dt changes
    if _state['K'] is None or _state['cached_dt'] != dt:
        A = np.eye(3)
        B = dt * np.eye(3)
        _state['K']         = _solve_dare(A, B, Q, R)
        _state['cached_dt'] = dt

    # Integral accumulation with anti-windup clamping
    if wind_enabled:
        _state['err_int'] = np.clip(
            _state['err_int'] + e * dt, -INT_CLAMP, INT_CLAMP
        )
    else:
        _state['err_int'][0] = 0.0
        _state['err_int'][1] = 0.0
        _state['err_int'][2] = float(np.clip(
            _state['err_int'][2] + e[2] * dt, -INT_CLAMP, INT_CLAMP
        ))

    # LQR-I control law:
    #   u = K*e  -  Kv*vel  +  Ki*integral(e)
    # K*e    : optimal proportional term from DARE; drives error to zero
    # Kv*vel : velocity damping; suppresses overshoot (like a D-term)
    # Ki*I   : integral correction; cancels steady-state wind offset
    u = _state['K'] @ e - KV * vel + KI @ _state['err_int']

    # Rotate XY commands from global into drone's yaw-body frame
    c = math.cos(yaw)
    s = math.sin(yaw)
    vx_body =  c * u[0] + s * u[1]
    vy_body = -s * u[0] + c * u[1]
    vz      =  u[2]

    # Yaw PD -- atan2 ensures shortest angular path to target heading
    yaw_err  = math.atan2(math.sin(tyaw - yaw), math.cos(tyaw - yaw))
    yaw_rate = KP_YAW * yaw_err - KD_YAW * (yaw_err - _state['prev_yaw_err']) / dt
    _state['prev_yaw_err'] = yaw_err

    # Saturate outputs within safe operating limits
    vx_out  = float(np.clip(vx_body,  -MAX_V,   MAX_V))
    vy_out  = float(np.clip(vy_body,  -MAX_V,   MAX_V))
    vz_out  = float(np.clip(vz,       -MAX_V,   MAX_V))
    yaw_out = float(np.clip(yaw_rate, -MAX_YAW, MAX_YAW))

    # Update live plot
    try:
        _update_plot(e, vx_out, vy_out, vz_out, dt, target_pos, wind_enabled)
    except Exception:
        pass   # never let plot failure crash the controller

    output = (vx_out, vy_out, vz_out, yaw_out)
    return output