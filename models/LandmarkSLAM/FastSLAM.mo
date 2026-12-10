// Planar landmark SLAM for the browser lab. The per-sample mathematics lives in a
// pure function so Rumoca can evaluate it as one discrete event: state is read
// with pre() and written once, which its canonical DAE lowering requires.
// Inputs: odometry (v_cmd, w_cmd) and one known-ID range/bearing landmark
// observation per sample; obs_id = 0 means no observation.
function FastSLAMStep "One FastSLAM 1.0 particle prediction, landmark EKF update and weighting"
  input Integer nP;
  input Integer nLm;
  input Real px[nP];
  input Real py[nP];
  input Real pt[nP];
  input Real w[nP];
  input Real lmx[nP, nLm];
  input Real lmy[nP, nLm];
  input Real lmP11[nP, nLm];
  input Real lmP12[nP, nLm];
  input Real lmP22[nP, nLm];
  input Real lmInit[nP, nLm];
  input Real seed;
  input Integer bestIn;
  input Real v_cmd;
  input Real w_cmd;
  input Integer obs_id;
  input Real obs_range;
  input Real obs_bearing;
  input Real dt;
  input Real r_range;
  input Real r_bearing;
  input Real motion_spread_v;
  input Real motion_spread_w;
  output Real pxOut[nP];
  output Real pyOut[nP];
  output Real ptOut[nP];
  output Real wOut[nP];
  output Real lmxOut[nP, nLm];
  output Real lmyOut[nP, nLm];
  output Real lmP11Out[nP, nLm];
  output Real lmP12Out[nP, nLm];
  output Real lmP22Out[nP, nLm];
  output Real lmInitOut[nP, nLm];
  output Real seedOut;
  output Integer best;
  output Real pose[3] "Weighted mean x, y, heading";
protected
  Real u1, u2, noise_v, noise_w, th;
  Real dx, dy, q_dist, sq_dist;
  Real H11, H12, H21, H22;
  Real S11, S12, S22, detS, Si11, Si12, Si22;
  Real K11, K12, K21, K22;
  Real P11, P12, P22;
  Real inn1, inn2, maha, w_sum, max_w, sin_sum, cos_sum;
algorithm
  pxOut := px; pyOut := py; ptOut := pt; wOut := w;
  lmxOut := lmx; lmyOut := lmy;
  lmP11Out := lmP11; lmP12Out := lmP12; lmP22Out := lmP22; lmInitOut := lmInit;
  seedOut := seed;
  best := bestIn;
  // --- 1. PARTICLE MOTION PREDICTION ---
  for p in 1:nP loop
    // Deterministic Park-Miller LCG; exact in double precision
    seedOut := mod(16807.0 * seedOut, 2147483647.0);
    u1 := seedOut / 2147483647.0 - 0.5;
    seedOut := mod(16807.0 * seedOut, 2147483647.0);
    u2 := seedOut / 2147483647.0 - 0.5;
    noise_v := v_cmd + u1 * motion_spread_v * 2.0;
    noise_w := w_cmd + u2 * motion_spread_w * 2.0;
    th := pt[p];
    pxOut[p] := px[p] + noise_v * cos(th) * dt;
    pyOut[p] := py[p] + noise_v * sin(th) * dt;
    ptOut[p] := atan2(sin(th + noise_w * dt), cos(th + noise_w * dt));
  end for;
  // --- 2. PER-PARTICLE LANDMARK EKF UPDATE & WEIGHTING ---
  if obs_id >= 1 and obs_id <= nLm then
    w_sum := 0.0;
    for p in 1:nP loop
      if lmInitOut[p, obs_id] < 0.5 then
        lmxOut[p, obs_id] := pxOut[p] + obs_range * cos(ptOut[p] + obs_bearing);
        lmyOut[p, obs_id] := pyOut[p] + obs_range * sin(ptOut[p] + obs_bearing);
        lmP11Out[p, obs_id] := 0.25;
        lmP12Out[p, obs_id] := 0.0;
        lmP22Out[p, obs_id] := 0.25;
        lmInitOut[p, obs_id] := 1.0;
      else
        dx := lmxOut[p, obs_id] - pxOut[p];
        dy := lmyOut[p, obs_id] - pyOut[p];
        q_dist := max(dx^2 + dy^2, 1e-9);
        sq_dist := sqrt(q_dist);
        inn1 := obs_range - sq_dist;
        inn2 := atan2(sin(obs_bearing - (atan2(dy, dx) - ptOut[p])),
          cos(obs_bearing - (atan2(dy, dx) - ptOut[p])));
        H11 := dx / sq_dist;
        H12 := dy / sq_dist;
        H21 := -dy / q_dist;
        H22 := dx / q_dist;
        P11 := lmP11Out[p, obs_id];
        P12 := lmP12Out[p, obs_id];
        P22 := lmP22Out[p, obs_id];
        S11 := H11*(H11*P11 + H12*P12) + H12*(H11*P12 + H12*P22) + r_range^2;
        S12 := H11*(H21*P11 + H22*P12) + H12*(H21*P12 + H22*P22);
        S22 := H21*(H21*P11 + H22*P12) + H22*(H21*P12 + H22*P22) + r_bearing^2;
        detS := S11 * S22 - S12 * S12;
        if detS > 1e-12 then
          Si11 := S22 / detS;
          Si12 := -S12 / detS;
          Si22 := S11 / detS;
          K11 := (P11*H11 + P12*H12)*Si11 + (P11*H21 + P12*H22)*Si12;
          K12 := (P11*H11 + P12*H12)*Si12 + (P11*H21 + P12*H22)*Si22;
          K21 := (P12*H11 + P22*H12)*Si11 + (P12*H21 + P22*H22)*Si12;
          K22 := (P12*H11 + P22*H12)*Si12 + (P12*H21 + P22*H22)*Si22;
          lmxOut[p, obs_id] := lmxOut[p, obs_id] + K11*inn1 + K12*inn2;
          lmyOut[p, obs_id] := lmyOut[p, obs_id] + K21*inn1 + K22*inn2;
          lmP11Out[p, obs_id] := (1.0 - K11*H11 - K12*H21)*P11 + (-K11*H12 - K12*H22)*P12;
          lmP12Out[p, obs_id] := (1.0 - K11*H11 - K12*H21)*P12 + (-K11*H12 - K12*H22)*P22;
          lmP22Out[p, obs_id] := (-K21*H11 - K22*H21)*P12 + (1.0 - K21*H12 - K22*H22)*P22;
          maha := inn1*(Si11*inn1 + Si12*inn2) + inn2*(Si12*inn1 + Si22*inn2);
          wOut[p] := wOut[p] * (1.0 / sqrt(max(detS, 1e-12))) * exp(-0.5 * min(maha, 50.0));
        end if;
      end if;
      w_sum := w_sum + wOut[p];
    end for;
    max_w := -1.0;
    for p in 1:nP loop
      wOut[p] := if w_sum > 1e-12 then wOut[p] / w_sum else 1.0 / nP;
      if wOut[p] > max_w then
        max_w := wOut[p];
        best := p;
      end if;
    end for;
  end if;
  // --- 3. COMPUTE WEIGHTED POSE ESTIMATE ---
  pose := zeros(3);
  sin_sum := 0.0;
  cos_sum := 0.0;
  for p in 1:nP loop
    pose[1] := pose[1] + wOut[p] * pxOut[p];
    pose[2] := pose[2] + wOut[p] * pyOut[p];
    sin_sum := sin_sum + wOut[p] * sin(ptOut[p]);
    cos_sum := cos_sum + wOut[p] * cos(ptOut[p]);
  end for;
  pose[3] := atan2(sin_sum, cos_sum);
end FastSLAMStep;

model FastSLAM
  "Discrete-time FastSLAM 1.0 (Rao-Blackwellized Particle Filter) for RGB-D landmarks"
  parameter Integer N_PARTICLES = 30 "Number of trajectory particles";
  parameter Integer N_LM = 20 "Maximum number of tracked landmarks";
  parameter Real dt = 0.05 "Sample period [s]";
  parameter Real r_range = 0.05 "D435 range measurement noise std [m]";
  parameter Real r_bearing = 0.02 "D435 bearing measurement noise std [rad]";
  parameter Real motion_spread_v = 0.04 "Particle velocity spread [m/s]";
  parameter Real motion_spread_w = 0.02 "Particle yaw-rate spread [rad/s]";
  input Real v_cmd "Linear velocity [m/s]";
  input Real w_cmd "Angular velocity [rad/s]";
  input Integer obs_id "Observed landmark ID (1..N_LM, 0 = none)";
  input Real obs_range "Measured range to landmark [m]";
  input Real obs_bearing "Measured bearing to landmark [rad]";
  output Real x_est "Weighted mean robot X [m]";
  output Real y_est "Weighted mean robot Y [m]";
  output Real theta_est "Weighted mean robot heading [rad]";
  output Real lm_x[N_LM] "Best-particle landmark X positions [m]";
  output Real lm_y[N_LM] "Best-particle landmark Y positions [m]";
protected
  discrete Real px[N_PARTICLES](each start = 0.0);
  discrete Real py[N_PARTICLES](each start = 0.0);
  discrete Real pt[N_PARTICLES](each start = 0.0);
  discrete Real w[N_PARTICLES](each start = 1.0 / N_PARTICLES);
  discrete Real lmx[N_PARTICLES, N_LM](each start = 0.0);
  discrete Real lmy[N_PARTICLES, N_LM](each start = 0.0);
  discrete Real lmP11[N_PARTICLES, N_LM](each start = 1.0);
  discrete Real lmP12[N_PARTICLES, N_LM](each start = 0.0);
  discrete Real lmP22[N_PARTICLES, N_LM](each start = 1.0);
  discrete Real lmInit[N_PARTICLES, N_LM](each start = 0.0);
  discrete Real rngSeed(start = 12345.0);
  discrete Integer best_p(start = 1);
  discrete Real pose[3](each start = 0.0);
equation
  when sample(0, dt) then
    (px, py, pt, w, lmx, lmy, lmP11, lmP12, lmP22, lmInit, rngSeed, best_p, pose) = FastSLAMStep(
      N_PARTICLES, N_LM, pre(px), pre(py), pre(pt), pre(w), pre(lmx), pre(lmy),
      pre(lmP11), pre(lmP12), pre(lmP22), pre(lmInit), pre(rngSeed), pre(best_p),
      v_cmd, w_cmd, obs_id, obs_range, obs_bearing, dt, r_range, r_bearing,
      motion_spread_v, motion_spread_w);
  end when;
  x_est = pose[1];
  y_est = pose[2];
  theta_est = pose[3];
  for i in 1:N_LM loop
    lm_x[i] = lmx[best_p, i];
    lm_y[i] = lmy[best_p, i];
  end for;
end FastSLAM;
