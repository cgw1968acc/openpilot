#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_4592265924807168520) {
   out_4592265924807168520[0] = delta_x[0] + nom_x[0];
   out_4592265924807168520[1] = delta_x[1] + nom_x[1];
   out_4592265924807168520[2] = delta_x[2] + nom_x[2];
   out_4592265924807168520[3] = delta_x[3] + nom_x[3];
   out_4592265924807168520[4] = delta_x[4] + nom_x[4];
   out_4592265924807168520[5] = delta_x[5] + nom_x[5];
   out_4592265924807168520[6] = delta_x[6] + nom_x[6];
   out_4592265924807168520[7] = delta_x[7] + nom_x[7];
   out_4592265924807168520[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_128780412339083371) {
   out_128780412339083371[0] = -nom_x[0] + true_x[0];
   out_128780412339083371[1] = -nom_x[1] + true_x[1];
   out_128780412339083371[2] = -nom_x[2] + true_x[2];
   out_128780412339083371[3] = -nom_x[3] + true_x[3];
   out_128780412339083371[4] = -nom_x[4] + true_x[4];
   out_128780412339083371[5] = -nom_x[5] + true_x[5];
   out_128780412339083371[6] = -nom_x[6] + true_x[6];
   out_128780412339083371[7] = -nom_x[7] + true_x[7];
   out_128780412339083371[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_5245345872392601953) {
   out_5245345872392601953[0] = 1.0;
   out_5245345872392601953[1] = 0.0;
   out_5245345872392601953[2] = 0.0;
   out_5245345872392601953[3] = 0.0;
   out_5245345872392601953[4] = 0.0;
   out_5245345872392601953[5] = 0.0;
   out_5245345872392601953[6] = 0.0;
   out_5245345872392601953[7] = 0.0;
   out_5245345872392601953[8] = 0.0;
   out_5245345872392601953[9] = 0.0;
   out_5245345872392601953[10] = 1.0;
   out_5245345872392601953[11] = 0.0;
   out_5245345872392601953[12] = 0.0;
   out_5245345872392601953[13] = 0.0;
   out_5245345872392601953[14] = 0.0;
   out_5245345872392601953[15] = 0.0;
   out_5245345872392601953[16] = 0.0;
   out_5245345872392601953[17] = 0.0;
   out_5245345872392601953[18] = 0.0;
   out_5245345872392601953[19] = 0.0;
   out_5245345872392601953[20] = 1.0;
   out_5245345872392601953[21] = 0.0;
   out_5245345872392601953[22] = 0.0;
   out_5245345872392601953[23] = 0.0;
   out_5245345872392601953[24] = 0.0;
   out_5245345872392601953[25] = 0.0;
   out_5245345872392601953[26] = 0.0;
   out_5245345872392601953[27] = 0.0;
   out_5245345872392601953[28] = 0.0;
   out_5245345872392601953[29] = 0.0;
   out_5245345872392601953[30] = 1.0;
   out_5245345872392601953[31] = 0.0;
   out_5245345872392601953[32] = 0.0;
   out_5245345872392601953[33] = 0.0;
   out_5245345872392601953[34] = 0.0;
   out_5245345872392601953[35] = 0.0;
   out_5245345872392601953[36] = 0.0;
   out_5245345872392601953[37] = 0.0;
   out_5245345872392601953[38] = 0.0;
   out_5245345872392601953[39] = 0.0;
   out_5245345872392601953[40] = 1.0;
   out_5245345872392601953[41] = 0.0;
   out_5245345872392601953[42] = 0.0;
   out_5245345872392601953[43] = 0.0;
   out_5245345872392601953[44] = 0.0;
   out_5245345872392601953[45] = 0.0;
   out_5245345872392601953[46] = 0.0;
   out_5245345872392601953[47] = 0.0;
   out_5245345872392601953[48] = 0.0;
   out_5245345872392601953[49] = 0.0;
   out_5245345872392601953[50] = 1.0;
   out_5245345872392601953[51] = 0.0;
   out_5245345872392601953[52] = 0.0;
   out_5245345872392601953[53] = 0.0;
   out_5245345872392601953[54] = 0.0;
   out_5245345872392601953[55] = 0.0;
   out_5245345872392601953[56] = 0.0;
   out_5245345872392601953[57] = 0.0;
   out_5245345872392601953[58] = 0.0;
   out_5245345872392601953[59] = 0.0;
   out_5245345872392601953[60] = 1.0;
   out_5245345872392601953[61] = 0.0;
   out_5245345872392601953[62] = 0.0;
   out_5245345872392601953[63] = 0.0;
   out_5245345872392601953[64] = 0.0;
   out_5245345872392601953[65] = 0.0;
   out_5245345872392601953[66] = 0.0;
   out_5245345872392601953[67] = 0.0;
   out_5245345872392601953[68] = 0.0;
   out_5245345872392601953[69] = 0.0;
   out_5245345872392601953[70] = 1.0;
   out_5245345872392601953[71] = 0.0;
   out_5245345872392601953[72] = 0.0;
   out_5245345872392601953[73] = 0.0;
   out_5245345872392601953[74] = 0.0;
   out_5245345872392601953[75] = 0.0;
   out_5245345872392601953[76] = 0.0;
   out_5245345872392601953[77] = 0.0;
   out_5245345872392601953[78] = 0.0;
   out_5245345872392601953[79] = 0.0;
   out_5245345872392601953[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_8448363604309091254) {
   out_8448363604309091254[0] = state[0];
   out_8448363604309091254[1] = state[1];
   out_8448363604309091254[2] = state[2];
   out_8448363604309091254[3] = state[3];
   out_8448363604309091254[4] = state[4];
   out_8448363604309091254[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_8448363604309091254[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_8448363604309091254[7] = state[7];
   out_8448363604309091254[8] = state[8];
}
void F_fun(double *state, double dt, double *out_2698804416223494469) {
   out_2698804416223494469[0] = 1;
   out_2698804416223494469[1] = 0;
   out_2698804416223494469[2] = 0;
   out_2698804416223494469[3] = 0;
   out_2698804416223494469[4] = 0;
   out_2698804416223494469[5] = 0;
   out_2698804416223494469[6] = 0;
   out_2698804416223494469[7] = 0;
   out_2698804416223494469[8] = 0;
   out_2698804416223494469[9] = 0;
   out_2698804416223494469[10] = 1;
   out_2698804416223494469[11] = 0;
   out_2698804416223494469[12] = 0;
   out_2698804416223494469[13] = 0;
   out_2698804416223494469[14] = 0;
   out_2698804416223494469[15] = 0;
   out_2698804416223494469[16] = 0;
   out_2698804416223494469[17] = 0;
   out_2698804416223494469[18] = 0;
   out_2698804416223494469[19] = 0;
   out_2698804416223494469[20] = 1;
   out_2698804416223494469[21] = 0;
   out_2698804416223494469[22] = 0;
   out_2698804416223494469[23] = 0;
   out_2698804416223494469[24] = 0;
   out_2698804416223494469[25] = 0;
   out_2698804416223494469[26] = 0;
   out_2698804416223494469[27] = 0;
   out_2698804416223494469[28] = 0;
   out_2698804416223494469[29] = 0;
   out_2698804416223494469[30] = 1;
   out_2698804416223494469[31] = 0;
   out_2698804416223494469[32] = 0;
   out_2698804416223494469[33] = 0;
   out_2698804416223494469[34] = 0;
   out_2698804416223494469[35] = 0;
   out_2698804416223494469[36] = 0;
   out_2698804416223494469[37] = 0;
   out_2698804416223494469[38] = 0;
   out_2698804416223494469[39] = 0;
   out_2698804416223494469[40] = 1;
   out_2698804416223494469[41] = 0;
   out_2698804416223494469[42] = 0;
   out_2698804416223494469[43] = 0;
   out_2698804416223494469[44] = 0;
   out_2698804416223494469[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_2698804416223494469[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_2698804416223494469[47] = -dt*stiffness_front*state[0]/state[1];
   out_2698804416223494469[48] = -dt*stiffness_front*state[0]/state[1];
   out_2698804416223494469[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_2698804416223494469[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_2698804416223494469[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_2698804416223494469[52] = dt*stiffness_front*state[0]/state[1];
   out_2698804416223494469[53] = -9.8100000000000005*dt;
   out_2698804416223494469[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_2698804416223494469[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_2698804416223494469[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2698804416223494469[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2698804416223494469[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_2698804416223494469[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_2698804416223494469[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_2698804416223494469[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_2698804416223494469[62] = 0;
   out_2698804416223494469[63] = 0;
   out_2698804416223494469[64] = 0;
   out_2698804416223494469[65] = 0;
   out_2698804416223494469[66] = 0;
   out_2698804416223494469[67] = 0;
   out_2698804416223494469[68] = 0;
   out_2698804416223494469[69] = 0;
   out_2698804416223494469[70] = 1;
   out_2698804416223494469[71] = 0;
   out_2698804416223494469[72] = 0;
   out_2698804416223494469[73] = 0;
   out_2698804416223494469[74] = 0;
   out_2698804416223494469[75] = 0;
   out_2698804416223494469[76] = 0;
   out_2698804416223494469[77] = 0;
   out_2698804416223494469[78] = 0;
   out_2698804416223494469[79] = 0;
   out_2698804416223494469[80] = 1;
}
void h_25(double *state, double *unused, double *out_8367141342406120756) {
   out_8367141342406120756[0] = state[6];
}
void H_25(double *state, double *unused, double *out_4907860487507489873) {
   out_4907860487507489873[0] = 0;
   out_4907860487507489873[1] = 0;
   out_4907860487507489873[2] = 0;
   out_4907860487507489873[3] = 0;
   out_4907860487507489873[4] = 0;
   out_4907860487507489873[5] = 0;
   out_4907860487507489873[6] = 1;
   out_4907860487507489873[7] = 0;
   out_4907860487507489873[8] = 0;
}
void h_24(double *state, double *unused, double *out_44463362716190860) {
   out_44463362716190860[0] = state[4];
   out_44463362716190860[1] = state[5];
}
void H_24(double *state, double *unused, double *out_2534814105481226447) {
   out_2534814105481226447[0] = 0;
   out_2534814105481226447[1] = 0;
   out_2534814105481226447[2] = 0;
   out_2534814105481226447[3] = 0;
   out_2534814105481226447[4] = 1;
   out_2534814105481226447[5] = 0;
   out_2534814105481226447[6] = 0;
   out_2534814105481226447[7] = 0;
   out_2534814105481226447[8] = 0;
   out_2534814105481226447[9] = 0;
   out_2534814105481226447[10] = 0;
   out_2534814105481226447[11] = 0;
   out_2534814105481226447[12] = 0;
   out_2534814105481226447[13] = 0;
   out_2534814105481226447[14] = 1;
   out_2534814105481226447[15] = 0;
   out_2534814105481226447[16] = 0;
   out_2534814105481226447[17] = 0;
}
void h_30(double *state, double *unused, double *out_3308767504953079924) {
   out_3308767504953079924[0] = state[4];
}
void H_30(double *state, double *unused, double *out_4778521540364249803) {
   out_4778521540364249803[0] = 0;
   out_4778521540364249803[1] = 0;
   out_4778521540364249803[2] = 0;
   out_4778521540364249803[3] = 0;
   out_4778521540364249803[4] = 1;
   out_4778521540364249803[5] = 0;
   out_4778521540364249803[6] = 0;
   out_4778521540364249803[7] = 0;
   out_4778521540364249803[8] = 0;
}
void h_26(double *state, double *unused, double *out_4476511306029221661) {
   out_4476511306029221661[0] = state[7];
}
void H_26(double *state, double *unused, double *out_1166357168633433649) {
   out_1166357168633433649[0] = 0;
   out_1166357168633433649[1] = 0;
   out_1166357168633433649[2] = 0;
   out_1166357168633433649[3] = 0;
   out_1166357168633433649[4] = 0;
   out_1166357168633433649[5] = 0;
   out_1166357168633433649[6] = 0;
   out_1166357168633433649[7] = 1;
   out_1166357168633433649[8] = 0;
}
void h_27(double *state, double *unused, double *out_653402070034355686) {
   out_653402070034355686[0] = state[3];
}
void H_27(double *state, double *unused, double *out_2603758228563824892) {
   out_2603758228563824892[0] = 0;
   out_2603758228563824892[1] = 0;
   out_2603758228563824892[2] = 0;
   out_2603758228563824892[3] = 1;
   out_2603758228563824892[4] = 0;
   out_2603758228563824892[5] = 0;
   out_2603758228563824892[6] = 0;
   out_2603758228563824892[7] = 0;
   out_2603758228563824892[8] = 0;
}
void h_29(double *state, double *unused, double *out_496215401683226541) {
   out_496215401683226541[0] = state[1];
}
void H_29(double *state, double *unused, double *out_890395501694273859) {
   out_890395501694273859[0] = 0;
   out_890395501694273859[1] = 1;
   out_890395501694273859[2] = 0;
   out_890395501694273859[3] = 0;
   out_890395501694273859[4] = 0;
   out_890395501694273859[5] = 0;
   out_890395501694273859[6] = 0;
   out_890395501694273859[7] = 0;
   out_890395501694273859[8] = 0;
}
void h_28(double *state, double *unused, double *out_1256717954710833203) {
   out_1256717954710833203[0] = state[0];
}
void H_28(double *state, double *unused, double *out_4192003515375256715) {
   out_4192003515375256715[0] = 1;
   out_4192003515375256715[1] = 0;
   out_4192003515375256715[2] = 0;
   out_4192003515375256715[3] = 0;
   out_4192003515375256715[4] = 0;
   out_4192003515375256715[5] = 0;
   out_4192003515375256715[6] = 0;
   out_4192003515375256715[7] = 0;
   out_4192003515375256715[8] = 0;
}
void h_31(double *state, double *unused, double *out_603876085585448315) {
   out_603876085585448315[0] = state[8];
}
void H_31(double *state, double *unused, double *out_4938506449384450301) {
   out_4938506449384450301[0] = 0;
   out_4938506449384450301[1] = 0;
   out_4938506449384450301[2] = 0;
   out_4938506449384450301[3] = 0;
   out_4938506449384450301[4] = 0;
   out_4938506449384450301[5] = 0;
   out_4938506449384450301[6] = 0;
   out_4938506449384450301[7] = 0;
   out_4938506449384450301[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_4592265924807168520) {
  err_fun(nom_x, delta_x, out_4592265924807168520);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_128780412339083371) {
  inv_err_fun(nom_x, true_x, out_128780412339083371);
}
void car_H_mod_fun(double *state, double *out_5245345872392601953) {
  H_mod_fun(state, out_5245345872392601953);
}
void car_f_fun(double *state, double dt, double *out_8448363604309091254) {
  f_fun(state,  dt, out_8448363604309091254);
}
void car_F_fun(double *state, double dt, double *out_2698804416223494469) {
  F_fun(state,  dt, out_2698804416223494469);
}
void car_h_25(double *state, double *unused, double *out_8367141342406120756) {
  h_25(state, unused, out_8367141342406120756);
}
void car_H_25(double *state, double *unused, double *out_4907860487507489873) {
  H_25(state, unused, out_4907860487507489873);
}
void car_h_24(double *state, double *unused, double *out_44463362716190860) {
  h_24(state, unused, out_44463362716190860);
}
void car_H_24(double *state, double *unused, double *out_2534814105481226447) {
  H_24(state, unused, out_2534814105481226447);
}
void car_h_30(double *state, double *unused, double *out_3308767504953079924) {
  h_30(state, unused, out_3308767504953079924);
}
void car_H_30(double *state, double *unused, double *out_4778521540364249803) {
  H_30(state, unused, out_4778521540364249803);
}
void car_h_26(double *state, double *unused, double *out_4476511306029221661) {
  h_26(state, unused, out_4476511306029221661);
}
void car_H_26(double *state, double *unused, double *out_1166357168633433649) {
  H_26(state, unused, out_1166357168633433649);
}
void car_h_27(double *state, double *unused, double *out_653402070034355686) {
  h_27(state, unused, out_653402070034355686);
}
void car_H_27(double *state, double *unused, double *out_2603758228563824892) {
  H_27(state, unused, out_2603758228563824892);
}
void car_h_29(double *state, double *unused, double *out_496215401683226541) {
  h_29(state, unused, out_496215401683226541);
}
void car_H_29(double *state, double *unused, double *out_890395501694273859) {
  H_29(state, unused, out_890395501694273859);
}
void car_h_28(double *state, double *unused, double *out_1256717954710833203) {
  h_28(state, unused, out_1256717954710833203);
}
void car_H_28(double *state, double *unused, double *out_4192003515375256715) {
  H_28(state, unused, out_4192003515375256715);
}
void car_h_31(double *state, double *unused, double *out_603876085585448315) {
  h_31(state, unused, out_603876085585448315);
}
void car_H_31(double *state, double *unused, double *out_4938506449384450301) {
  H_31(state, unused, out_4938506449384450301);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
