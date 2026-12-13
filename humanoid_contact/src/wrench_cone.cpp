#include "humanoid_contact/wrench_cone.hpp"

#include <stdexcept>

namespace hc::contact {

WrenchConeMatrix rectangleWrenchCone(double mu, double X, double Y) {
  if (!(mu > 0.0 && X > 0.0 && Y > 0.0)) throw std::invalid_argument("rectangleWrenchCone: parameters must be positive");
  // w = [fx fy fz tx ty tz]. A force f at corner r = (x, y, 0) gives tau = r x f = (y fz, -x fz, x fy - y fx).
  WrenchConeMatrix U = WrenchConeMatrix::Zero();
  int r = 0;
  auto row = [&](double fx, double fy, double fz, double tx, double ty, double tz) {
    U.row(r++) << fx, fy, fz, tx, ty, tz;
  };
  // Friction pyramid of the net force: |fx| <= mu fz, |fy| <= mu fz.
  row(1, 0, -mu, 0, 0, 0);
  row(-1, 0, -mu, 0, 0, 0);
  row(0, 1, -mu, 0, 0, 0);
  row(0, -1, -mu, 0, 0, 0);
  // Centre of pressure inside the rectangle: |tx| <= Y fz, |ty| <= X fz.
  row(0, 0, -Y, 1, 0, 0);
  row(0, 0, -Y, -1, 0, 0);
  row(0, 0, -X, 0, 1, 0);
  row(0, 0, -X, 0, -1, 0);
  // Torsion: tau_min <= tz <= tau_max with
  //   tau_min = -mu (X + Y) fz + |Y fx - mu tx| + |X fy - mu ty|,
  //   tau_max =  mu (X + Y) fz - |Y fx + mu tx| - |X fy + mu ty|; each |.| expanded into both signs.
  for (double s1 : {1.0, -1.0})
    for (double s2 : {1.0, -1.0}) {
      row(s1 * Y, s2 * X, -mu * (X + Y), -s1 * mu, -s2 * mu, -1);  // tau_min - tz <= 0
      row(s1 * Y, s2 * X, -mu * (X + Y), s1 * mu, s2 * mu, 1);     // tz - tau_max <= 0
    }
  return U;
}

FrictionPyramidMatrix pointFrictionPyramid(double mu) {
  FrictionPyramidMatrix P;
  P << 1, 0, -mu,  //  f_x - mu f_z <= 0
      -1, 0, -mu,  // -f_x - mu f_z <= 0
      0, 1, -mu,   //  f_y - mu f_z <= 0
      0, -1, -mu;  // -f_y - mu f_z <= 0
  return P;
}

}  // namespace hc::contact
