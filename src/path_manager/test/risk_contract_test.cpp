#include <cmath>
#include <cstdio>
#include <limits>
#include <string>

#include "path_planner/risk_shape.h"

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool ok, const std::string &what) {
  if (ok) {
    ++g_pass;
    std::printf("  [OK]   %s\n", what.c_str());
  } else {
    ++g_fail;
    std::printf("  [FAIL] %s\n", what.c_str());
  }
}

// ── property 1/2/3: the shape itself ────────────────────────────────────
void testShapeProperties() {
  std::printf("\n[1-3] shape properties (exponent-agnostic)\n");

  check(std::abs(mmp::risk::shape(0.0) - 1.0) < 1e-15,
        "maximum at the centre: shape(0) == 1");

  bool boundary_zero = true;
  for (double q : {1.0, 1.0 + 1e-12, 1.5, 10.0, 1e9}) {
    if (mmp::risk::shape(q) != 0.0) boundary_zero = false;
  }
  check(boundary_zero, "zero at and beyond the boundary: shape(q >= 1) == 0");

  // NaN must not leak a value. The comparison is written so an unordered
  // result takes the zero branch; a naive `if (q >= 1.0) return 0` would
  // return the NaN-derived u*u instead.
  check(mmp::risk::shape(std::numeric_limits<double>::quiet_NaN()) == 0.0,
        "NaN radius yields 0, not a NaN moat");

  bool monotone = true, bounded = true, finite = true;
  double prev = mmp::risk::shape(0.0);
  for (int i = 1; i <= 20000; ++i) {
    const double q = i * (1.2 / 20000.0);
    const double v = mmp::risk::shape(q);
    if (v > prev + 1e-15) monotone = false;
    if (v < 0.0 || v > 1.0) bounded = false;
    if (!std::isfinite(v)) finite = false;
    prev = v;
  }
  check(monotone, "monotonically non-increasing in q (20000 samples)");
  check(bounded, "stays within [0, 1]");
  check(finite, "finite everywhere sampled");

  // The centre value must not depend on the shape at all: it is peak*visibility
  // for ANY exponent, which is why it is safe to pin as an exact number.
  check(std::abs(mmp::risk::shape(0.0) * 0.8 - 0.8) < 1e-15,
        "centre value is peak exactly, independent of the exponent");
}

// ── property 5: value and analytic derivative agree ─────────────────────
void testDerivativeAgreement() {
  std::printf("\n[5] analytic derivative matches the value it differentiates\n");

  bool agrees = true;
  double worst = 0.0, worst_q = -1.0;
  const double h = 1e-6;
  for (int i = 1; i < 1000; ++i) {
    const double q = i * (1.0 / 1000.0);
    if (q - h <= 0.0 || q + h >= 1.0) continue;
    const double numeric =
        (mmp::risk::shape(q + h) - mmp::risk::shape(q - h)) / (2.0 * h);
    const double analytic = mmp::risk::shapeDeriv(q);
    const double err = std::abs(numeric - analytic);
    if (err > worst) { worst = err; worst_q = q; }
    if (err > 1e-7) agrees = false;
  }
  std::printf("         worst |numeric - analytic| = %.3e at q=%.3f\n",
              worst, worst_q);
  check(agrees, "central difference matches shapeDeriv within 1e-7");

  bool non_positive = true;
  for (int i = 0; i <= 1200; ++i) {
    if (mmp::risk::shapeDeriv(i * 0.001) > 0.0) non_positive = false;
  }
  check(non_positive, "derivative is non-positive everywhere (property 2)");
  check(mmp::risk::shapeDeriv(1.0) == 0.0 &&
            mmp::risk::shapeDeriv(2.0) == 0.0,
        "derivative is 0 outside the envelope");
}

// ── property 6 (PA-7): admissible peak ──────────────────────────────────
void testPeakValidation() {
  std::printf("\n[6] PA-7: peak is admissible only in (0, 1]\n");

  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();

  bool accepts_valid = true;
  for (double p : {1e-9, 0.1, 0.5, 0.8, 1.0}) {
    if (!mmp::risk::isValidPeak(p)) accepts_valid = false;
  }
  check(accepts_valid, "accepts (0, 1]: 1e-9, 0.1, 0.5, 0.8, 1.0");

  struct Case { double v; const char *name; };
  const Case bad[] = {
      {0.0, "zero"},        {-0.0, "negative zero"}, {-1.0, "negative"},
      {-1e-9, "tiny negative"}, {1.0 + 1e-12, "just above 1"},
      {1.5, "> 1"},         {100.0, "legacy risk level 100"},
      {inf, "+Inf"},        {-inf, "-Inf"},          {nan, "NaN"},
  };
  bool rejects_all = true;
  for (const auto &c : bad) {
    if (mmp::risk::isValidPeak(c.v)) {
      rejects_all = false;
      std::printf("         accepted %s (%.3g) — must not\n", c.name, c.v);
    }
  }
  check(rejects_all,
        "rejects 0, -0, negative, >1, +/-Inf, NaN (10 cases)");
}

}  // namespace

int main() {
  testShapeProperties();
  testDerivativeAgreement();
  testPeakValidation();
  std::printf("risk_contract_test: passed=%d failed=%d\n", g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}
