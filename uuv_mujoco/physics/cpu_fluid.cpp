// FP64 loads for one Standard hull. No engine state crosses this boundary.
#include <cmath>
#include <cstddef>
#include <omp.h>

namespace {
struct Sample {
  double velocity[6], linear[6], quadratic[6];
  double com[3], cob[3], center[3], centroid[3];
  double fraction, volume, lift, torque_scale, density, gravity, heave;
  double point[3], buoyancy[6], drag[6];
};

void hydrostatic(Sample& s) {
  for (int i = 0; i < 3; ++i)
    s.point[i] = s.cob[i] + (s.centroid[i] - s.center[i]);
  const double displaced = s.volume * s.fraction * s.lift;
  const double force = s.density * s.gravity * displaced;
  for (double& v : s.buoyancy) v = 0.0;
  s.buoyancy[2] = force;
  if (std::abs(s.torque_scale) > 1.e-9) {
    s.buoyancy[3] = (s.point[1] - s.com[1]) * force * s.torque_scale;
    s.buoyancy[4] = -(s.point[0] - s.com[0]) * force * s.torque_scale;
  }
}

void damping(Sample& s) {
  for (int i = 0; i < 6; ++i) {
    const double v = s.velocity[i];
    const double scale = i == 2 ? s.heave : 1.0;
    const double linear = s.linear[i] * s.fraction * scale;
    const double quadratic = s.quadratic[i] * s.fraction * scale;
    s.drag[i] = (0.0 - linear * v) - quadratic * std::abs(v) * v;
  }
}
}  // namespace

// Each lane owns disjoint output fields. The team joins before the caller
// can use a result or replace this sample. Never accept a reduced team.
extern "C" int uuv_loads_v1(Sample* s, std::size_t bytes, int threads) {
  if (!s || bytes != sizeof(Sample)) return 0;
  if (threads == 1) {
    hydrostatic(*s);
    damping(*s);
    return 1;
  }
  int actual = 0;
  #pragma omp parallel num_threads(2) default(none) shared(s, actual)
  {
    if (omp_get_thread_num() == 0) {
      actual = omp_get_num_threads();
      hydrostatic(*s);
    } else {
      damping(*s);
    }
  }
  return actual;
}
