// Planar landmark SLAM for the browser lab. The per-sample mathematics lives in a
// pure function so Rumoca can evaluate it as one discrete event: state is read
// with pre() and written once, which its canonical DAE lowering requires.
// Inputs: odometry (v_cmd, w_cmd) and one known-ID range/bearing landmark
// observation per sample; obs_id = 0 means no observation.
function EKFSLAMStep "One EKF-SLAM prediction and range-bearing update"
  input Integer nLm;
  input Real mu[3 + 2 * nLm];
  input Real P[3 + 2 * nLm, 3 + 2 * nLm];
  input Real initialized[nLm];
  input Real v_cmd;
  input Real w_cmd;
  input Integer obs_id;
  input Real obs_range;
  input Real obs_bearing;
  input Real dt;
  input Real q_v;
  input Real q_w;
  input Real r_range;
  input Real r_bearing;
  output Real muOut[3 + 2 * nLm];
  output Real POut[3 + 2 * nLm, 3 + 2 * nLm];
  output Real initializedOut[nLm];
protected
  Integer n = 3 + 2 * nLm;
  Real G[3 + 2 * nLm, 3 + 2 * nLm];
  Real H[2, 3 + 2 * nLm];
  Real PHt[3 + 2 * nLm, 2];
  Real S[2, 2];
  Real S_inv[2, 2];
  Real K[3 + 2 * nLm, 2];
  Real innov[2];
  Real theta0, dx, dy, q_dist, sq_dist, detS;
  Integer idx;
algorithm
  muOut := mu;
  initializedOut := initialized;
  // --- 1. PREDICTION STEP ---
  theta0 := mu[3];
  muOut[1] := mu[1] + v_cmd * cos(theta0) * dt;
  muOut[2] := mu[2] + v_cmd * sin(theta0) * dt;
  muOut[3] := atan2(sin(theta0 + w_cmd * dt), cos(theta0 + w_cmd * dt));
  G := identity(n);
  G[1, 3] := -v_cmd * sin(muOut[3]) * dt;
  G[2, 3] := v_cmd * cos(muOut[3]) * dt;
  POut := G * P * transpose(G);
  POut[1, 1] := POut[1, 1] + (q_v * dt)^2;
  POut[2, 2] := POut[2, 2] + (q_v * dt)^2;
  POut[3, 3] := POut[3, 3] + (q_w * dt)^2;
  // --- 2. MEASUREMENT UPDATE STEP ---
  if obs_id >= 1 and obs_id <= nLm then
    idx := 3 + 2 * (obs_id - 1) + 1;
    if initializedOut[obs_id] < 0.5 then
      muOut[idx] := muOut[1] + obs_range * cos(muOut[3] + obs_bearing);
      muOut[idx + 1] := muOut[2] + obs_range * sin(muOut[3] + obs_bearing);
      initializedOut[obs_id] := 1.0;
    else
      dx := muOut[idx] - muOut[1];
      dy := muOut[idx + 1] - muOut[2];
      q_dist := max(dx^2 + dy^2, 1e-9);
      sq_dist := sqrt(q_dist);
      innov[1] := obs_range - sq_dist;
      innov[2] := atan2(sin(obs_bearing - (atan2(dy, dx) - muOut[3])),
        cos(obs_bearing - (atan2(dy, dx) - muOut[3])));
      H := zeros(2, n);
      H[1, 1] := -dx / sq_dist;
      H[1, 2] := -dy / sq_dist;
      H[2, 1] := dy / q_dist;
      H[2, 2] := -dx / q_dist;
      H[2, 3] := -1.0;
      H[1, idx] := dx / sq_dist;
      H[1, idx + 1] := dy / sq_dist;
      H[2, idx] := -dy / q_dist;
      H[2, idx + 1] := dx / q_dist;
      PHt := POut * transpose(H);
      S := H * PHt;
      S[1, 1] := S[1, 1] + r_range^2;
      S[2, 2] := S[2, 2] + r_bearing^2;
      detS := S[1, 1] * S[2, 2] - S[1, 2] * S[2, 1];
      if abs(detS) > 1e-12 then
        S_inv[1, 1] := S[2, 2] / detS;
        S_inv[1, 2] := -S[1, 2] / detS;
        S_inv[2, 1] := -S[2, 1] / detS;
        S_inv[2, 2] := S[1, 1] / detS;
        K := PHt * S_inv;
        muOut := muOut + K * innov;
        muOut[3] := atan2(sin(muOut[3]), cos(muOut[3]));
        POut := (identity(n) - K * H) * POut;
      end if;
    end if;
  end if;
end EKFSLAMStep;

model EKF_SLAM
  "Discrete-time EKF-SLAM for RGB-D landmark observations (browser/WASM compatible)"
  parameter Integer N_LM = 20 "Maximum number of tracked landmarks";
  parameter Real dt = 0.05 "Sample period [s]";
  parameter Real q_v = 0.05 "Linear velocity process noise std [m/s]";
  parameter Real q_w = 0.02 "Angular velocity process noise std [rad/s]";
  parameter Real r_range = 0.05 "D435 depth/range measurement noise std [m]";
  parameter Real r_bearing = 0.02 "D435 bearing measurement noise std [rad]";
  input Real v_cmd "Linear velocity [m/s]";
  input Real w_cmd "Angular velocity [rad/s]";
  input Integer obs_id "Observed landmark ID (1..N_LM, 0 = none)";
  input Real obs_range "Measured range to landmark [m]";
  input Real obs_bearing "Measured bearing to landmark [rad]";
  output Real x_est "Estimated robot X [m]";
  output Real y_est "Estimated robot Y [m]";
  output Real theta_est "Estimated robot heading [rad]";
  output Real lm_x[N_LM] "Estimated landmark X positions [m]";
  output Real lm_y[N_LM] "Estimated landmark Y positions [m]";
protected
  parameter Integer DIM = 3 + 2 * N_LM;
  discrete Real mu[DIM](each start = 0.0) "Joint state vector [x, y, theta, lx1, ly1, ...]";
  discrete Real P[DIM, DIM](start = diagonal(cat(1, fill(1e-4, 3), fill(1e3, DIM - 3)))) "Joint state covariance";
  discrete Real initialized[N_LM](each start = 0.0) "1 once a landmark has been seen";
equation
  when sample(0, dt) then
    (mu, P, initialized) = EKFSLAMStep(N_LM, pre(mu), pre(P), pre(initialized),
      v_cmd, w_cmd, obs_id, obs_range, obs_bearing, dt, q_v, q_w, r_range, r_bearing);
  end when;
  x_est = mu[1];
  y_est = mu[2];
  theta_est = mu[3];
  for i in 1:N_LM loop
    lm_x[i] = mu[3 + 2 * (i - 1) + 1];
    lm_y[i] = mu[3 + 2 * (i - 1) + 2];
  end for;
end EKF_SLAM;
