// estimator.h - multiplicative extended Kalman filter (MEKF) for spacecraft attitude + gyro bias.
//
//   state : 3-vector attitude error (body frame, small-angle) + 3-vector gyro bias
//   nominal attitude is carried as a quaternion q (body -> inertial), reset after every update
//   propagate : gyro rate with bias removed, exact quaternion integration, covariance via
//               Phi = I + F dt + (F dt)^2 / 2  with  F = [[-[w x], -I], [0, 0]]
//   updates  : star tracker (attitude quaternion) and vector sensors (sun, magnetic field)
//              through a common Joseph-form 3-measurement update with chi-square innovation gating
//
// Plain float arithmetic, fixed-size arrays, no heap: runs on the ESP32 as-is.
#pragma once
#include <cmath>
#include <cstring>

#include "core/mathx.h"

namespace sc {

struct EkfParams {
    float gyro_arw = 1.2e-4f;     // rad/s/sqrt(Hz)   angle random walk (process noise on attitude)
    float gyro_rrw = 4e-6f;       // rad/s^2/sqrt(Hz) rate random walk (process noise on bias)
    float st_sigma = 2.5e-4f;     // rad  star tracker, per axis
    float sun_sigma = 1.0e-2f;    // rad  sun sensor unit-vector error
    float mag_sigma = 8.0e-2f;    // rad  magnetometer incl. (slowly varying, hence heavily de-weighted) field-model error
    float att_floor_deg = 2.0f;
    float mag_period_s = 20.0f;   // magnetometer update interval once the star tracker has locked (systematic error: do not over-count)   // covariance floor while no star tracker fix is available
    float gate_chi2 = 16.3f;      // 3 DOF, 99.9 %
    float init_att_sigma = 0.05f; // rad  after TRIAD
    float init_bias_sigma = 2e-3f;
};

struct UpdateResult {
    bool used = false;      // measurement accepted and applied
    bool rejected = false;  // failed the innovation gate
    float innov_deg = 0;    // angle between measured and predicted quantity
};

class Mekf {
public:
    Quatf q;
    Vec3f bias;
    bool initialized = false;
    bool freeze_bias = false;   // do not learn gyro bias (gyro untrusted)
    float att_floor = 0;   // rad: minimum attitude 1-sigma (models unmodelled sensor/model error when no star tracker fix)
    float P[6][6];

    void Init(const Quatf& q0, float att_sigma, float bias_sigma, const Vec3f& bias0 = Vec3f()) {
        q = Normalized(q0);
        bias = bias0;
        std::memset(&P[0][0], 0, sizeof(P));
        for (int i = 0; i < 3; ++i) { P[i][i] = att_sigma * att_sigma; P[i + 3][i + 3] = bias_sigma * bias_sigma; }
        initialized = true;
    }

    void Predict(const Vec3f& gyro, float dt, const EkfParams& p, float q_scale = 1.0f) {
        if (!initialized) return;
        Vec3f w = gyro - bias;
        q = Integrate(q, w, dt);
        // Phi = I + F dt + (F dt)^2 / 2
        Mat3f W = Skew(w);
        Mat3f A = W * dt;                 // [w x] dt
        Mat3f A2 = A * A;
        float Phi[6][6];
        std::memset(Phi, 0, sizeof(Phi));
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                Phi[i][j] = (i == j ? 1.0f : 0.0f) - A.m[i][j] + 0.5f * A2.m[i][j];
                Phi[i][j + 3] = (i == j ? -dt : 0.0f) + 0.5f * A.m[i][j] * dt;
            }
            Phi[i + 3][i + 3] = 1.0f;
        }
        float PhiP[6][6], Pn[6][6];
        Mul(Phi, P, PhiP);
        MulT(PhiP, Phi, Pn);
        const float sv2 = p.gyro_arw * p.gyro_arw * q_scale, su2 = p.gyro_rrw * p.gyro_rrw * q_scale;
        const float d_att = sv2 * dt + su2 * dt * dt * dt / 3.0f;
        const float d_cross = -su2 * dt * dt * 0.5f;
        const float d_bias = su2 * dt;
        for (int i = 0; i < 3; ++i) {
            Pn[i][i] += d_att;
            Pn[i][i + 3] += d_cross;
            Pn[i + 3][i] += d_cross;
            Pn[i + 3][i + 3] += d_bias;
        }
        Symmetrize(Pn);
        const float f2 = att_floor * att_floor;
        for (int i = 0; i < 3; ++i) if (Pn[i][i] < f2) Pn[i][i] = f2;
        std::memcpy(&P[0][0], &Pn[0][0], sizeof(P));
    }

    // Star tracker: full attitude quaternion measurement.
    UpdateResult UpdateQuat(const Quatf& q_meas, float sigma, float gate) {
        UpdateResult r;
        if (!initialized) return r;
        Vec3f y = ErrorVec(q, q_meas);  // body-frame rotation from estimate to measurement
        r.innov_deg = Norm(y) * float(kRad2Deg);
        Mat3f H;  // identity on the attitude block
        Apply(H, y, sigma, gate, r);
        return r;
    }

    // Vector sensor: b_meas (unit, body) against a known inertial reference direction.
    UpdateResult UpdateVector(const Vec3f& b_meas, const Vec3f& v_ref_i, float sigma, float gate, bool learn_bias = true) {
        UpdateResult r;
        if (!initialized) return r;
        Vec3f b_pred = Normalized(RotateInv(q, v_ref_i));
        Vec3f y = b_meas - b_pred;
        r.innov_deg = AngleBetween(b_meas, b_pred) * float(kRad2Deg);
        Mat3f H = Skew(b_pred);  // d(b)/d(dtheta) = [b x]
        Apply(H, y, sigma, gate, r, learn_bias);
        return r;
    }

    // Would a star-tracker measurement pass the gate? (no state change) Used to heal a sensor declared failed.
    bool TestQuat(const Quatf& q_meas, float sigma, float gate) const {
        if (!initialized) return false;
        Vec3f y = ErrorVec(q, q_meas);
        Mat3f S = Mat3f::Zero();
        for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) S.m[i][j] = P[i][j];
        for (int i = 0; i < 3; ++i) S.m[i][i] += sigma * sigma;
        return Dot(y, Inverse(S) * y) <= gate;
    }
    // Adaptive covariance inflation: tells the filter "your estimate may be worse than you think".
    void Inflate(float att_sigma, float bias_sigma) {
        for (int i = 0; i < 3; ++i) { P[i][i] += att_sigma * att_sigma; P[i + 3][i + 3] += bias_sigma * bias_sigma; }
    }

    Vec3f SigmaDeg() const {
        return {std::sqrt(std::fmax(P[0][0], 0.0f)) * float(kRad2Deg), std::sqrt(std::fmax(P[1][1], 0.0f)) * float(kRad2Deg),
                std::sqrt(std::fmax(P[2][2], 0.0f)) * float(kRad2Deg)};
    }
    float BiasSigmaDps() const {
        return std::sqrt(std::fmax((P[3][3] + P[4][4] + P[5][5]) / 3.0f, 0.0f)) * float(kRad2Deg);
    }
    bool Healthy() const {
        if (!initialized) return true;
        if (!Finite(q) || !Finite(bias)) return false;
        for (int i = 0; i < 6; ++i) if (!std::isfinite(P[i][i]) || P[i][i] < -1e-9f) return false;
        return true;
    }

private:
    static void Mul(const float A[6][6], const float B[6][6], float C[6][6]) {
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) {
                float s = 0;
                for (int k = 0; k < 6; ++k) s += A[i][k] * B[k][j];
                C[i][j] = s;
            }
    }
    static void MulT(const float A[6][6], const float B[6][6], float C[6][6]) {  // C = A * B^T
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) {
                float s = 0;
                for (int k = 0; k < 6; ++k) s += A[i][k] * B[j][k];
                C[i][j] = s;
            }
    }
    static void Symmetrize(float M[6][6]) {
        for (int i = 0; i < 6; ++i)
            for (int j = i + 1; j < 6; ++j) { float a = 0.5f * (M[i][j] + M[j][i]); M[i][j] = M[j][i] = a; }
    }

    // Shared update with H = [Hth 0]: S = Hth P_tt Hth^T + R, K = P H^T S^-1, Joseph covariance update.
    void Apply(const Mat3f& Hth, const Vec3f& y, float sigma, float gate, UpdateResult& res, bool learn_bias = true) {
        // HP (3x6) = Hth * P[0:3][:]
        float HP[3][6];
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 6; ++j)
                HP[i][j] = Hth.m[i][0] * P[0][j] + Hth.m[i][1] * P[1][j] + Hth.m[i][2] * P[2][j];
        Mat3f S = Mat3f::Zero();
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) S.m[i][j] = HP[i][0] * Hth.m[j][0] + HP[i][1] * Hth.m[j][1] + HP[i][2] * Hth.m[j][2];
        for (int i = 0; i < 3; ++i) S.m[i][i] += sigma * sigma;
        Mat3f Si = Inverse(S);
        Vec3f Siy = Si * y;
        float chi2 = Dot(y, Siy);
        if (!(chi2 <= gate)) { res.rejected = true; return; }
        // K (6x3) = (HP)^T S^-1
        float K[6][3];
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 3; ++j) K[i][j] = HP[0][i] * Si.m[0][j] + HP[1][i] * Si.m[1][j] + HP[2][i] * Si.m[2][j];
        float dx[6];
        for (int i = 0; i < 6; ++i) dx[i] = K[i][0] * y.x + K[i][1] * y.y + K[i][2] * y.z;
        // Joseph: P = (I - K H) P (I - K H)^T + K R K^T
        float A[6][6];
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) {
                float kh = j < 3 ? K[i][0] * Hth.m[0][j] + K[i][1] * Hth.m[1][j] + K[i][2] * Hth.m[2][j] : 0.0f;
                A[i][j] = (i == j ? 1.0f : 0.0f) - kh;
            }
        float AP[6][6], Pn[6][6];
        Mul(A, P, AP);
        MulT(AP, A, Pn);
        const float r2 = sigma * sigma;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 6; ++j) Pn[i][j] += r2 * (K[i][0] * K[j][0] + K[i][1] * K[j][1] + K[i][2] * K[j][2]);
        Symmetrize(Pn);
        std::memcpy(&P[0][0], &Pn[0][0], sizeof(P));
        // Apply the correction and reset the attitude error.
        q = Normalized(q * FromRotVec(Vec3f(dx[0], dx[1], dx[2])));
        if (!freeze_bias && learn_bias) bias += Vec3f(dx[3], dx[4], dx[5]);
        res.used = true;
    }
};

// TRIAD attitude from two vector pairs (body, inertial); the first pair is trusted more.
inline bool Triad(const Vec3f& b1, const Vec3f& b2, const Vec3f& i1, const Vec3f& i2, Quatf* out) {
    Vec3f t1b = Normalized(b1), t1i = Normalized(i1);
    Vec3f c_b = Cross(t1b, b2), c_i = Cross(t1i, i2);
    if (Norm(c_b) < 0.05f || Norm(c_i) < 0.05f) return false;  // nearly parallel
    Vec3f t2b = Normalized(c_b), t2i = Normalized(c_i);
    Vec3f t3b = Cross(t1b, t2b), t3i = Cross(t1i, t2i);
    // R_ib = [t1i t2i t3i] [t1b t2b t3b]^T
    Mat3f Ai, Ab;
    Vec3f ci[3] = {t1i, t2i, t3i}, cb[3] = {t1b, t2b, t3b};
    for (int c = 0; c < 3; ++c) for (int r = 0; r < 3; ++r) { Ai.m[r][c] = ci[c][r]; Ab.m[r][c] = cb[c][r]; }
    *out = FromDcm(Ai * Transpose(Ab));
    return true;
}

}  // namespace sc
