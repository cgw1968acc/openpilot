#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_4592265924807168520);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_128780412339083371);
void car_H_mod_fun(double *state, double *out_5245345872392601953);
void car_f_fun(double *state, double dt, double *out_8448363604309091254);
void car_F_fun(double *state, double dt, double *out_2698804416223494469);
void car_h_25(double *state, double *unused, double *out_8367141342406120756);
void car_H_25(double *state, double *unused, double *out_4907860487507489873);
void car_h_24(double *state, double *unused, double *out_44463362716190860);
void car_H_24(double *state, double *unused, double *out_2534814105481226447);
void car_h_30(double *state, double *unused, double *out_3308767504953079924);
void car_H_30(double *state, double *unused, double *out_4778521540364249803);
void car_h_26(double *state, double *unused, double *out_4476511306029221661);
void car_H_26(double *state, double *unused, double *out_1166357168633433649);
void car_h_27(double *state, double *unused, double *out_653402070034355686);
void car_H_27(double *state, double *unused, double *out_2603758228563824892);
void car_h_29(double *state, double *unused, double *out_496215401683226541);
void car_H_29(double *state, double *unused, double *out_890395501694273859);
void car_h_28(double *state, double *unused, double *out_1256717954710833203);
void car_H_28(double *state, double *unused, double *out_4192003515375256715);
void car_h_31(double *state, double *unused, double *out_603876085585448315);
void car_H_31(double *state, double *unused, double *out_4938506449384450301);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}