// Offline geometry reproduction with NUC Gazebo Classic's installed ODE library.
#include <cmath>
#include <iomanip>
#include <iostream>
#include <gazebo/ode/ode.h>

int main() {
  dInitODE();
  dGeomID box = dCreateBox(nullptr, .037, .101, .026);
  dGeomID ray = dCreateRay(nullptr, 19.9);
  dGeomRaySetClosestHit(ray,1);
  std::cout << std::setprecision(12) << "azimuth_deg,elevation_rad,nominal_height_mm,geom_hit,range_m,reported_hit_height_mm\n";
  for (double a : {20.,22.,24.,26.,28.}) {
    for (double e : {-25*M_PI/180.,-7*M_PI/180.,-2e-6,-1.1e-6,-9e-7,-5e-7,-1e-8,0.,1.e-8,5e-7}) {
      const double az=a*M_PI/180.;
      const double x=std::cos(e)*std::cos(az),y=std::cos(e)*std::sin(az),z=std::sin(e);
      dGeomSetPosition(box,.079,0,.040);
      dGeomRaySet(ray,.1*x,.1*y,.101+.1*z,x,y,z);
      dContactGeom c{};
      int hit=dCollide(ray,box,1,&c,sizeof(c));
      std::cout<< a << ',' << e << ",101," << hit << ',';
      if(hit) std::cout << (.1+c.depth) << ',' << c.pos[2]*1000;
      else std::cout << ',';
      std::cout << '\n';
    }
  }
  dGeomDestroy(ray);
  dGeomDestroy(box);
  dCloseODE();
}
