#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_7908601092820935346);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_1400288437507214838);
void pose_H_mod_fun(double *state, double *out_6713643850884592746);
void pose_f_fun(double *state, double dt, double *out_1561536200115743870);
void pose_F_fun(double *state, double dt, double *out_34173736463127788);
void pose_h_4(double *state, double *unused, double *out_2002613913278012792);
void pose_H_4(double *state, double *unused, double *out_3513233949783122722);
void pose_h_10(double *state, double *unused, double *out_1180948231547511611);
void pose_H_10(double *state, double *unused, double *out_6026771430940262821);
void pose_h_13(double *state, double *unused, double *out_6113349544836317806);
void pose_H_13(double *state, double *unused, double *out_7322878915609727965);
void pose_h_14(double *state, double *unused, double *out_1125648407493871551);
void pose_H_14(double *state, double *unused, double *out_430445517487750426);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}