#include "pose.h"

namespace {
#define DIM 18
#define EDIM 18
#define MEDIM 18
typedef void (*Hfun)(double *, double *, double *);
const static double MAHA_THRESH_4 = 7.814727903251177;
const static double MAHA_THRESH_10 = 7.814727903251177;
const static double MAHA_THRESH_13 = 7.814727903251177;
const static double MAHA_THRESH_14 = 7.814727903251177;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_7908601092820935346) {
   out_7908601092820935346[0] = delta_x[0] + nom_x[0];
   out_7908601092820935346[1] = delta_x[1] + nom_x[1];
   out_7908601092820935346[2] = delta_x[2] + nom_x[2];
   out_7908601092820935346[3] = delta_x[3] + nom_x[3];
   out_7908601092820935346[4] = delta_x[4] + nom_x[4];
   out_7908601092820935346[5] = delta_x[5] + nom_x[5];
   out_7908601092820935346[6] = delta_x[6] + nom_x[6];
   out_7908601092820935346[7] = delta_x[7] + nom_x[7];
   out_7908601092820935346[8] = delta_x[8] + nom_x[8];
   out_7908601092820935346[9] = delta_x[9] + nom_x[9];
   out_7908601092820935346[10] = delta_x[10] + nom_x[10];
   out_7908601092820935346[11] = delta_x[11] + nom_x[11];
   out_7908601092820935346[12] = delta_x[12] + nom_x[12];
   out_7908601092820935346[13] = delta_x[13] + nom_x[13];
   out_7908601092820935346[14] = delta_x[14] + nom_x[14];
   out_7908601092820935346[15] = delta_x[15] + nom_x[15];
   out_7908601092820935346[16] = delta_x[16] + nom_x[16];
   out_7908601092820935346[17] = delta_x[17] + nom_x[17];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_1400288437507214838) {
   out_1400288437507214838[0] = -nom_x[0] + true_x[0];
   out_1400288437507214838[1] = -nom_x[1] + true_x[1];
   out_1400288437507214838[2] = -nom_x[2] + true_x[2];
   out_1400288437507214838[3] = -nom_x[3] + true_x[3];
   out_1400288437507214838[4] = -nom_x[4] + true_x[4];
   out_1400288437507214838[5] = -nom_x[5] + true_x[5];
   out_1400288437507214838[6] = -nom_x[6] + true_x[6];
   out_1400288437507214838[7] = -nom_x[7] + true_x[7];
   out_1400288437507214838[8] = -nom_x[8] + true_x[8];
   out_1400288437507214838[9] = -nom_x[9] + true_x[9];
   out_1400288437507214838[10] = -nom_x[10] + true_x[10];
   out_1400288437507214838[11] = -nom_x[11] + true_x[11];
   out_1400288437507214838[12] = -nom_x[12] + true_x[12];
   out_1400288437507214838[13] = -nom_x[13] + true_x[13];
   out_1400288437507214838[14] = -nom_x[14] + true_x[14];
   out_1400288437507214838[15] = -nom_x[15] + true_x[15];
   out_1400288437507214838[16] = -nom_x[16] + true_x[16];
   out_1400288437507214838[17] = -nom_x[17] + true_x[17];
}
void H_mod_fun(double *state, double *out_6713643850884592746) {
   out_6713643850884592746[0] = 1.0;
   out_6713643850884592746[1] = 0.0;
   out_6713643850884592746[2] = 0.0;
   out_6713643850884592746[3] = 0.0;
   out_6713643850884592746[4] = 0.0;
   out_6713643850884592746[5] = 0.0;
   out_6713643850884592746[6] = 0.0;
   out_6713643850884592746[7] = 0.0;
   out_6713643850884592746[8] = 0.0;
   out_6713643850884592746[9] = 0.0;
   out_6713643850884592746[10] = 0.0;
   out_6713643850884592746[11] = 0.0;
   out_6713643850884592746[12] = 0.0;
   out_6713643850884592746[13] = 0.0;
   out_6713643850884592746[14] = 0.0;
   out_6713643850884592746[15] = 0.0;
   out_6713643850884592746[16] = 0.0;
   out_6713643850884592746[17] = 0.0;
   out_6713643850884592746[18] = 0.0;
   out_6713643850884592746[19] = 1.0;
   out_6713643850884592746[20] = 0.0;
   out_6713643850884592746[21] = 0.0;
   out_6713643850884592746[22] = 0.0;
   out_6713643850884592746[23] = 0.0;
   out_6713643850884592746[24] = 0.0;
   out_6713643850884592746[25] = 0.0;
   out_6713643850884592746[26] = 0.0;
   out_6713643850884592746[27] = 0.0;
   out_6713643850884592746[28] = 0.0;
   out_6713643850884592746[29] = 0.0;
   out_6713643850884592746[30] = 0.0;
   out_6713643850884592746[31] = 0.0;
   out_6713643850884592746[32] = 0.0;
   out_6713643850884592746[33] = 0.0;
   out_6713643850884592746[34] = 0.0;
   out_6713643850884592746[35] = 0.0;
   out_6713643850884592746[36] = 0.0;
   out_6713643850884592746[37] = 0.0;
   out_6713643850884592746[38] = 1.0;
   out_6713643850884592746[39] = 0.0;
   out_6713643850884592746[40] = 0.0;
   out_6713643850884592746[41] = 0.0;
   out_6713643850884592746[42] = 0.0;
   out_6713643850884592746[43] = 0.0;
   out_6713643850884592746[44] = 0.0;
   out_6713643850884592746[45] = 0.0;
   out_6713643850884592746[46] = 0.0;
   out_6713643850884592746[47] = 0.0;
   out_6713643850884592746[48] = 0.0;
   out_6713643850884592746[49] = 0.0;
   out_6713643850884592746[50] = 0.0;
   out_6713643850884592746[51] = 0.0;
   out_6713643850884592746[52] = 0.0;
   out_6713643850884592746[53] = 0.0;
   out_6713643850884592746[54] = 0.0;
   out_6713643850884592746[55] = 0.0;
   out_6713643850884592746[56] = 0.0;
   out_6713643850884592746[57] = 1.0;
   out_6713643850884592746[58] = 0.0;
   out_6713643850884592746[59] = 0.0;
   out_6713643850884592746[60] = 0.0;
   out_6713643850884592746[61] = 0.0;
   out_6713643850884592746[62] = 0.0;
   out_6713643850884592746[63] = 0.0;
   out_6713643850884592746[64] = 0.0;
   out_6713643850884592746[65] = 0.0;
   out_6713643850884592746[66] = 0.0;
   out_6713643850884592746[67] = 0.0;
   out_6713643850884592746[68] = 0.0;
   out_6713643850884592746[69] = 0.0;
   out_6713643850884592746[70] = 0.0;
   out_6713643850884592746[71] = 0.0;
   out_6713643850884592746[72] = 0.0;
   out_6713643850884592746[73] = 0.0;
   out_6713643850884592746[74] = 0.0;
   out_6713643850884592746[75] = 0.0;
   out_6713643850884592746[76] = 1.0;
   out_6713643850884592746[77] = 0.0;
   out_6713643850884592746[78] = 0.0;
   out_6713643850884592746[79] = 0.0;
   out_6713643850884592746[80] = 0.0;
   out_6713643850884592746[81] = 0.0;
   out_6713643850884592746[82] = 0.0;
   out_6713643850884592746[83] = 0.0;
   out_6713643850884592746[84] = 0.0;
   out_6713643850884592746[85] = 0.0;
   out_6713643850884592746[86] = 0.0;
   out_6713643850884592746[87] = 0.0;
   out_6713643850884592746[88] = 0.0;
   out_6713643850884592746[89] = 0.0;
   out_6713643850884592746[90] = 0.0;
   out_6713643850884592746[91] = 0.0;
   out_6713643850884592746[92] = 0.0;
   out_6713643850884592746[93] = 0.0;
   out_6713643850884592746[94] = 0.0;
   out_6713643850884592746[95] = 1.0;
   out_6713643850884592746[96] = 0.0;
   out_6713643850884592746[97] = 0.0;
   out_6713643850884592746[98] = 0.0;
   out_6713643850884592746[99] = 0.0;
   out_6713643850884592746[100] = 0.0;
   out_6713643850884592746[101] = 0.0;
   out_6713643850884592746[102] = 0.0;
   out_6713643850884592746[103] = 0.0;
   out_6713643850884592746[104] = 0.0;
   out_6713643850884592746[105] = 0.0;
   out_6713643850884592746[106] = 0.0;
   out_6713643850884592746[107] = 0.0;
   out_6713643850884592746[108] = 0.0;
   out_6713643850884592746[109] = 0.0;
   out_6713643850884592746[110] = 0.0;
   out_6713643850884592746[111] = 0.0;
   out_6713643850884592746[112] = 0.0;
   out_6713643850884592746[113] = 0.0;
   out_6713643850884592746[114] = 1.0;
   out_6713643850884592746[115] = 0.0;
   out_6713643850884592746[116] = 0.0;
   out_6713643850884592746[117] = 0.0;
   out_6713643850884592746[118] = 0.0;
   out_6713643850884592746[119] = 0.0;
   out_6713643850884592746[120] = 0.0;
   out_6713643850884592746[121] = 0.0;
   out_6713643850884592746[122] = 0.0;
   out_6713643850884592746[123] = 0.0;
   out_6713643850884592746[124] = 0.0;
   out_6713643850884592746[125] = 0.0;
   out_6713643850884592746[126] = 0.0;
   out_6713643850884592746[127] = 0.0;
   out_6713643850884592746[128] = 0.0;
   out_6713643850884592746[129] = 0.0;
   out_6713643850884592746[130] = 0.0;
   out_6713643850884592746[131] = 0.0;
   out_6713643850884592746[132] = 0.0;
   out_6713643850884592746[133] = 1.0;
   out_6713643850884592746[134] = 0.0;
   out_6713643850884592746[135] = 0.0;
   out_6713643850884592746[136] = 0.0;
   out_6713643850884592746[137] = 0.0;
   out_6713643850884592746[138] = 0.0;
   out_6713643850884592746[139] = 0.0;
   out_6713643850884592746[140] = 0.0;
   out_6713643850884592746[141] = 0.0;
   out_6713643850884592746[142] = 0.0;
   out_6713643850884592746[143] = 0.0;
   out_6713643850884592746[144] = 0.0;
   out_6713643850884592746[145] = 0.0;
   out_6713643850884592746[146] = 0.0;
   out_6713643850884592746[147] = 0.0;
   out_6713643850884592746[148] = 0.0;
   out_6713643850884592746[149] = 0.0;
   out_6713643850884592746[150] = 0.0;
   out_6713643850884592746[151] = 0.0;
   out_6713643850884592746[152] = 1.0;
   out_6713643850884592746[153] = 0.0;
   out_6713643850884592746[154] = 0.0;
   out_6713643850884592746[155] = 0.0;
   out_6713643850884592746[156] = 0.0;
   out_6713643850884592746[157] = 0.0;
   out_6713643850884592746[158] = 0.0;
   out_6713643850884592746[159] = 0.0;
   out_6713643850884592746[160] = 0.0;
   out_6713643850884592746[161] = 0.0;
   out_6713643850884592746[162] = 0.0;
   out_6713643850884592746[163] = 0.0;
   out_6713643850884592746[164] = 0.0;
   out_6713643850884592746[165] = 0.0;
   out_6713643850884592746[166] = 0.0;
   out_6713643850884592746[167] = 0.0;
   out_6713643850884592746[168] = 0.0;
   out_6713643850884592746[169] = 0.0;
   out_6713643850884592746[170] = 0.0;
   out_6713643850884592746[171] = 1.0;
   out_6713643850884592746[172] = 0.0;
   out_6713643850884592746[173] = 0.0;
   out_6713643850884592746[174] = 0.0;
   out_6713643850884592746[175] = 0.0;
   out_6713643850884592746[176] = 0.0;
   out_6713643850884592746[177] = 0.0;
   out_6713643850884592746[178] = 0.0;
   out_6713643850884592746[179] = 0.0;
   out_6713643850884592746[180] = 0.0;
   out_6713643850884592746[181] = 0.0;
   out_6713643850884592746[182] = 0.0;
   out_6713643850884592746[183] = 0.0;
   out_6713643850884592746[184] = 0.0;
   out_6713643850884592746[185] = 0.0;
   out_6713643850884592746[186] = 0.0;
   out_6713643850884592746[187] = 0.0;
   out_6713643850884592746[188] = 0.0;
   out_6713643850884592746[189] = 0.0;
   out_6713643850884592746[190] = 1.0;
   out_6713643850884592746[191] = 0.0;
   out_6713643850884592746[192] = 0.0;
   out_6713643850884592746[193] = 0.0;
   out_6713643850884592746[194] = 0.0;
   out_6713643850884592746[195] = 0.0;
   out_6713643850884592746[196] = 0.0;
   out_6713643850884592746[197] = 0.0;
   out_6713643850884592746[198] = 0.0;
   out_6713643850884592746[199] = 0.0;
   out_6713643850884592746[200] = 0.0;
   out_6713643850884592746[201] = 0.0;
   out_6713643850884592746[202] = 0.0;
   out_6713643850884592746[203] = 0.0;
   out_6713643850884592746[204] = 0.0;
   out_6713643850884592746[205] = 0.0;
   out_6713643850884592746[206] = 0.0;
   out_6713643850884592746[207] = 0.0;
   out_6713643850884592746[208] = 0.0;
   out_6713643850884592746[209] = 1.0;
   out_6713643850884592746[210] = 0.0;
   out_6713643850884592746[211] = 0.0;
   out_6713643850884592746[212] = 0.0;
   out_6713643850884592746[213] = 0.0;
   out_6713643850884592746[214] = 0.0;
   out_6713643850884592746[215] = 0.0;
   out_6713643850884592746[216] = 0.0;
   out_6713643850884592746[217] = 0.0;
   out_6713643850884592746[218] = 0.0;
   out_6713643850884592746[219] = 0.0;
   out_6713643850884592746[220] = 0.0;
   out_6713643850884592746[221] = 0.0;
   out_6713643850884592746[222] = 0.0;
   out_6713643850884592746[223] = 0.0;
   out_6713643850884592746[224] = 0.0;
   out_6713643850884592746[225] = 0.0;
   out_6713643850884592746[226] = 0.0;
   out_6713643850884592746[227] = 0.0;
   out_6713643850884592746[228] = 1.0;
   out_6713643850884592746[229] = 0.0;
   out_6713643850884592746[230] = 0.0;
   out_6713643850884592746[231] = 0.0;
   out_6713643850884592746[232] = 0.0;
   out_6713643850884592746[233] = 0.0;
   out_6713643850884592746[234] = 0.0;
   out_6713643850884592746[235] = 0.0;
   out_6713643850884592746[236] = 0.0;
   out_6713643850884592746[237] = 0.0;
   out_6713643850884592746[238] = 0.0;
   out_6713643850884592746[239] = 0.0;
   out_6713643850884592746[240] = 0.0;
   out_6713643850884592746[241] = 0.0;
   out_6713643850884592746[242] = 0.0;
   out_6713643850884592746[243] = 0.0;
   out_6713643850884592746[244] = 0.0;
   out_6713643850884592746[245] = 0.0;
   out_6713643850884592746[246] = 0.0;
   out_6713643850884592746[247] = 1.0;
   out_6713643850884592746[248] = 0.0;
   out_6713643850884592746[249] = 0.0;
   out_6713643850884592746[250] = 0.0;
   out_6713643850884592746[251] = 0.0;
   out_6713643850884592746[252] = 0.0;
   out_6713643850884592746[253] = 0.0;
   out_6713643850884592746[254] = 0.0;
   out_6713643850884592746[255] = 0.0;
   out_6713643850884592746[256] = 0.0;
   out_6713643850884592746[257] = 0.0;
   out_6713643850884592746[258] = 0.0;
   out_6713643850884592746[259] = 0.0;
   out_6713643850884592746[260] = 0.0;
   out_6713643850884592746[261] = 0.0;
   out_6713643850884592746[262] = 0.0;
   out_6713643850884592746[263] = 0.0;
   out_6713643850884592746[264] = 0.0;
   out_6713643850884592746[265] = 0.0;
   out_6713643850884592746[266] = 1.0;
   out_6713643850884592746[267] = 0.0;
   out_6713643850884592746[268] = 0.0;
   out_6713643850884592746[269] = 0.0;
   out_6713643850884592746[270] = 0.0;
   out_6713643850884592746[271] = 0.0;
   out_6713643850884592746[272] = 0.0;
   out_6713643850884592746[273] = 0.0;
   out_6713643850884592746[274] = 0.0;
   out_6713643850884592746[275] = 0.0;
   out_6713643850884592746[276] = 0.0;
   out_6713643850884592746[277] = 0.0;
   out_6713643850884592746[278] = 0.0;
   out_6713643850884592746[279] = 0.0;
   out_6713643850884592746[280] = 0.0;
   out_6713643850884592746[281] = 0.0;
   out_6713643850884592746[282] = 0.0;
   out_6713643850884592746[283] = 0.0;
   out_6713643850884592746[284] = 0.0;
   out_6713643850884592746[285] = 1.0;
   out_6713643850884592746[286] = 0.0;
   out_6713643850884592746[287] = 0.0;
   out_6713643850884592746[288] = 0.0;
   out_6713643850884592746[289] = 0.0;
   out_6713643850884592746[290] = 0.0;
   out_6713643850884592746[291] = 0.0;
   out_6713643850884592746[292] = 0.0;
   out_6713643850884592746[293] = 0.0;
   out_6713643850884592746[294] = 0.0;
   out_6713643850884592746[295] = 0.0;
   out_6713643850884592746[296] = 0.0;
   out_6713643850884592746[297] = 0.0;
   out_6713643850884592746[298] = 0.0;
   out_6713643850884592746[299] = 0.0;
   out_6713643850884592746[300] = 0.0;
   out_6713643850884592746[301] = 0.0;
   out_6713643850884592746[302] = 0.0;
   out_6713643850884592746[303] = 0.0;
   out_6713643850884592746[304] = 1.0;
   out_6713643850884592746[305] = 0.0;
   out_6713643850884592746[306] = 0.0;
   out_6713643850884592746[307] = 0.0;
   out_6713643850884592746[308] = 0.0;
   out_6713643850884592746[309] = 0.0;
   out_6713643850884592746[310] = 0.0;
   out_6713643850884592746[311] = 0.0;
   out_6713643850884592746[312] = 0.0;
   out_6713643850884592746[313] = 0.0;
   out_6713643850884592746[314] = 0.0;
   out_6713643850884592746[315] = 0.0;
   out_6713643850884592746[316] = 0.0;
   out_6713643850884592746[317] = 0.0;
   out_6713643850884592746[318] = 0.0;
   out_6713643850884592746[319] = 0.0;
   out_6713643850884592746[320] = 0.0;
   out_6713643850884592746[321] = 0.0;
   out_6713643850884592746[322] = 0.0;
   out_6713643850884592746[323] = 1.0;
}
void f_fun(double *state, double dt, double *out_1561536200115743870) {
   out_1561536200115743870[0] = atan2((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), -(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]));
   out_1561536200115743870[1] = asin(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]));
   out_1561536200115743870[2] = atan2(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), -(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]));
   out_1561536200115743870[3] = dt*state[12] + state[3];
   out_1561536200115743870[4] = dt*state[13] + state[4];
   out_1561536200115743870[5] = dt*state[14] + state[5];
   out_1561536200115743870[6] = state[6];
   out_1561536200115743870[7] = state[7];
   out_1561536200115743870[8] = state[8];
   out_1561536200115743870[9] = state[9];
   out_1561536200115743870[10] = state[10];
   out_1561536200115743870[11] = state[11];
   out_1561536200115743870[12] = state[12];
   out_1561536200115743870[13] = state[13];
   out_1561536200115743870[14] = state[14];
   out_1561536200115743870[15] = state[15];
   out_1561536200115743870[16] = state[16];
   out_1561536200115743870[17] = state[17];
}
void F_fun(double *state, double dt, double *out_34173736463127788) {
   out_34173736463127788[0] = ((-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*cos(state[0])*cos(state[1]) - sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*cos(state[0])*cos(state[1]) - sin(dt*state[6])*sin(state[0])*cos(dt*state[7])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_34173736463127788[1] = ((-sin(dt*state[6])*sin(dt*state[8]) - sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*cos(state[1]) - (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*sin(state[1]) - sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(state[0]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*sin(state[1]) + (-sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) + sin(dt*state[8])*cos(dt*state[6]))*cos(state[1]) - sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(state[0]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_34173736463127788[2] = 0;
   out_34173736463127788[3] = 0;
   out_34173736463127788[4] = 0;
   out_34173736463127788[5] = 0;
   out_34173736463127788[6] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(dt*cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) - dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_34173736463127788[7] = (-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[6])*sin(dt*state[7])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[6])*sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) - dt*sin(dt*state[6])*sin(state[1])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + (-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))*(-dt*sin(dt*state[7])*cos(dt*state[6])*cos(state[0])*cos(state[1]) + dt*sin(dt*state[8])*sin(state[0])*cos(dt*state[6])*cos(dt*state[7])*cos(state[1]) - dt*sin(state[1])*cos(dt*state[6])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_34173736463127788[8] = ((dt*sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + dt*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (dt*sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]))*(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2)) + ((dt*sin(dt*state[6])*sin(dt*state[8]) + dt*sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (-dt*sin(dt*state[6])*cos(dt*state[8]) + dt*sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]))*(-(sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) + (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) - sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/(pow(-(sin(dt*state[6])*sin(dt*state[8]) + sin(dt*state[7])*cos(dt*state[6])*cos(dt*state[8]))*sin(state[1]) + (-sin(dt*state[6])*cos(dt*state[8]) + sin(dt*state[7])*sin(dt*state[8])*cos(dt*state[6]))*sin(state[0])*cos(state[1]) + cos(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2) + pow((sin(dt*state[6])*sin(dt*state[7])*sin(dt*state[8]) + cos(dt*state[6])*cos(dt*state[8]))*sin(state[0])*cos(state[1]) - (sin(dt*state[6])*sin(dt*state[7])*cos(dt*state[8]) - sin(dt*state[8])*cos(dt*state[6]))*sin(state[1]) + sin(dt*state[6])*cos(dt*state[7])*cos(state[0])*cos(state[1]), 2));
   out_34173736463127788[9] = 0;
   out_34173736463127788[10] = 0;
   out_34173736463127788[11] = 0;
   out_34173736463127788[12] = 0;
   out_34173736463127788[13] = 0;
   out_34173736463127788[14] = 0;
   out_34173736463127788[15] = 0;
   out_34173736463127788[16] = 0;
   out_34173736463127788[17] = 0;
   out_34173736463127788[18] = (-sin(dt*state[7])*sin(state[0])*cos(state[1]) - sin(dt*state[8])*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_34173736463127788[19] = (-sin(dt*state[7])*sin(state[1])*cos(state[0]) + sin(dt*state[8])*sin(state[0])*sin(state[1])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_34173736463127788[20] = 0;
   out_34173736463127788[21] = 0;
   out_34173736463127788[22] = 0;
   out_34173736463127788[23] = 0;
   out_34173736463127788[24] = 0;
   out_34173736463127788[25] = (dt*sin(dt*state[7])*sin(dt*state[8])*sin(state[0])*cos(state[1]) - dt*sin(dt*state[7])*sin(state[1])*cos(dt*state[8]) + dt*cos(dt*state[7])*cos(state[0])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_34173736463127788[26] = (-dt*sin(dt*state[8])*sin(state[1])*cos(dt*state[7]) - dt*sin(state[0])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/sqrt(1 - pow(sin(dt*state[7])*cos(state[0])*cos(state[1]) - sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1]) + sin(state[1])*cos(dt*state[7])*cos(dt*state[8]), 2));
   out_34173736463127788[27] = 0;
   out_34173736463127788[28] = 0;
   out_34173736463127788[29] = 0;
   out_34173736463127788[30] = 0;
   out_34173736463127788[31] = 0;
   out_34173736463127788[32] = 0;
   out_34173736463127788[33] = 0;
   out_34173736463127788[34] = 0;
   out_34173736463127788[35] = 0;
   out_34173736463127788[36] = ((sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_34173736463127788[37] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-sin(dt*state[7])*sin(state[2])*cos(state[0])*cos(state[1]) + sin(dt*state[8])*sin(state[0])*sin(state[2])*cos(dt*state[7])*cos(state[1]) - sin(state[1])*sin(state[2])*cos(dt*state[7])*cos(dt*state[8]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(-sin(dt*state[7])*cos(state[0])*cos(state[1])*cos(state[2]) + sin(dt*state[8])*sin(state[0])*cos(dt*state[7])*cos(state[1])*cos(state[2]) - sin(state[1])*cos(dt*state[7])*cos(dt*state[8])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_34173736463127788[38] = ((-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (-sin(state[0])*sin(state[1])*sin(state[2]) - cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_34173736463127788[39] = 0;
   out_34173736463127788[40] = 0;
   out_34173736463127788[41] = 0;
   out_34173736463127788[42] = 0;
   out_34173736463127788[43] = (-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))*(dt*(sin(state[0])*cos(state[2]) - sin(state[1])*sin(state[2])*cos(state[0]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*sin(state[2])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + ((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))*(dt*(-sin(state[0])*sin(state[2]) - sin(state[1])*cos(state[0])*cos(state[2]))*cos(dt*state[7]) - dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[7])*sin(dt*state[8]) - dt*sin(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_34173736463127788[44] = (dt*(sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*sin(state[2])*cos(dt*state[7])*cos(state[1]))*(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2)) + (dt*(sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*cos(dt*state[7])*cos(dt*state[8]) - dt*sin(dt*state[8])*cos(dt*state[7])*cos(state[1])*cos(state[2]))*((-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) - (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) - sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]))/(pow(-(sin(state[0])*sin(state[2]) + sin(state[1])*cos(state[0])*cos(state[2]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*cos(state[2]) - sin(state[2])*cos(state[0]))*sin(dt*state[8])*cos(dt*state[7]) + cos(dt*state[7])*cos(dt*state[8])*cos(state[1])*cos(state[2]), 2) + pow(-(-sin(state[0])*cos(state[2]) + sin(state[1])*sin(state[2])*cos(state[0]))*sin(dt*state[7]) + (sin(state[0])*sin(state[1])*sin(state[2]) + cos(state[0])*cos(state[2]))*sin(dt*state[8])*cos(dt*state[7]) + sin(state[2])*cos(dt*state[7])*cos(dt*state[8])*cos(state[1]), 2));
   out_34173736463127788[45] = 0;
   out_34173736463127788[46] = 0;
   out_34173736463127788[47] = 0;
   out_34173736463127788[48] = 0;
   out_34173736463127788[49] = 0;
   out_34173736463127788[50] = 0;
   out_34173736463127788[51] = 0;
   out_34173736463127788[52] = 0;
   out_34173736463127788[53] = 0;
   out_34173736463127788[54] = 0;
   out_34173736463127788[55] = 0;
   out_34173736463127788[56] = 0;
   out_34173736463127788[57] = 1;
   out_34173736463127788[58] = 0;
   out_34173736463127788[59] = 0;
   out_34173736463127788[60] = 0;
   out_34173736463127788[61] = 0;
   out_34173736463127788[62] = 0;
   out_34173736463127788[63] = 0;
   out_34173736463127788[64] = 0;
   out_34173736463127788[65] = 0;
   out_34173736463127788[66] = dt;
   out_34173736463127788[67] = 0;
   out_34173736463127788[68] = 0;
   out_34173736463127788[69] = 0;
   out_34173736463127788[70] = 0;
   out_34173736463127788[71] = 0;
   out_34173736463127788[72] = 0;
   out_34173736463127788[73] = 0;
   out_34173736463127788[74] = 0;
   out_34173736463127788[75] = 0;
   out_34173736463127788[76] = 1;
   out_34173736463127788[77] = 0;
   out_34173736463127788[78] = 0;
   out_34173736463127788[79] = 0;
   out_34173736463127788[80] = 0;
   out_34173736463127788[81] = 0;
   out_34173736463127788[82] = 0;
   out_34173736463127788[83] = 0;
   out_34173736463127788[84] = 0;
   out_34173736463127788[85] = dt;
   out_34173736463127788[86] = 0;
   out_34173736463127788[87] = 0;
   out_34173736463127788[88] = 0;
   out_34173736463127788[89] = 0;
   out_34173736463127788[90] = 0;
   out_34173736463127788[91] = 0;
   out_34173736463127788[92] = 0;
   out_34173736463127788[93] = 0;
   out_34173736463127788[94] = 0;
   out_34173736463127788[95] = 1;
   out_34173736463127788[96] = 0;
   out_34173736463127788[97] = 0;
   out_34173736463127788[98] = 0;
   out_34173736463127788[99] = 0;
   out_34173736463127788[100] = 0;
   out_34173736463127788[101] = 0;
   out_34173736463127788[102] = 0;
   out_34173736463127788[103] = 0;
   out_34173736463127788[104] = dt;
   out_34173736463127788[105] = 0;
   out_34173736463127788[106] = 0;
   out_34173736463127788[107] = 0;
   out_34173736463127788[108] = 0;
   out_34173736463127788[109] = 0;
   out_34173736463127788[110] = 0;
   out_34173736463127788[111] = 0;
   out_34173736463127788[112] = 0;
   out_34173736463127788[113] = 0;
   out_34173736463127788[114] = 1;
   out_34173736463127788[115] = 0;
   out_34173736463127788[116] = 0;
   out_34173736463127788[117] = 0;
   out_34173736463127788[118] = 0;
   out_34173736463127788[119] = 0;
   out_34173736463127788[120] = 0;
   out_34173736463127788[121] = 0;
   out_34173736463127788[122] = 0;
   out_34173736463127788[123] = 0;
   out_34173736463127788[124] = 0;
   out_34173736463127788[125] = 0;
   out_34173736463127788[126] = 0;
   out_34173736463127788[127] = 0;
   out_34173736463127788[128] = 0;
   out_34173736463127788[129] = 0;
   out_34173736463127788[130] = 0;
   out_34173736463127788[131] = 0;
   out_34173736463127788[132] = 0;
   out_34173736463127788[133] = 1;
   out_34173736463127788[134] = 0;
   out_34173736463127788[135] = 0;
   out_34173736463127788[136] = 0;
   out_34173736463127788[137] = 0;
   out_34173736463127788[138] = 0;
   out_34173736463127788[139] = 0;
   out_34173736463127788[140] = 0;
   out_34173736463127788[141] = 0;
   out_34173736463127788[142] = 0;
   out_34173736463127788[143] = 0;
   out_34173736463127788[144] = 0;
   out_34173736463127788[145] = 0;
   out_34173736463127788[146] = 0;
   out_34173736463127788[147] = 0;
   out_34173736463127788[148] = 0;
   out_34173736463127788[149] = 0;
   out_34173736463127788[150] = 0;
   out_34173736463127788[151] = 0;
   out_34173736463127788[152] = 1;
   out_34173736463127788[153] = 0;
   out_34173736463127788[154] = 0;
   out_34173736463127788[155] = 0;
   out_34173736463127788[156] = 0;
   out_34173736463127788[157] = 0;
   out_34173736463127788[158] = 0;
   out_34173736463127788[159] = 0;
   out_34173736463127788[160] = 0;
   out_34173736463127788[161] = 0;
   out_34173736463127788[162] = 0;
   out_34173736463127788[163] = 0;
   out_34173736463127788[164] = 0;
   out_34173736463127788[165] = 0;
   out_34173736463127788[166] = 0;
   out_34173736463127788[167] = 0;
   out_34173736463127788[168] = 0;
   out_34173736463127788[169] = 0;
   out_34173736463127788[170] = 0;
   out_34173736463127788[171] = 1;
   out_34173736463127788[172] = 0;
   out_34173736463127788[173] = 0;
   out_34173736463127788[174] = 0;
   out_34173736463127788[175] = 0;
   out_34173736463127788[176] = 0;
   out_34173736463127788[177] = 0;
   out_34173736463127788[178] = 0;
   out_34173736463127788[179] = 0;
   out_34173736463127788[180] = 0;
   out_34173736463127788[181] = 0;
   out_34173736463127788[182] = 0;
   out_34173736463127788[183] = 0;
   out_34173736463127788[184] = 0;
   out_34173736463127788[185] = 0;
   out_34173736463127788[186] = 0;
   out_34173736463127788[187] = 0;
   out_34173736463127788[188] = 0;
   out_34173736463127788[189] = 0;
   out_34173736463127788[190] = 1;
   out_34173736463127788[191] = 0;
   out_34173736463127788[192] = 0;
   out_34173736463127788[193] = 0;
   out_34173736463127788[194] = 0;
   out_34173736463127788[195] = 0;
   out_34173736463127788[196] = 0;
   out_34173736463127788[197] = 0;
   out_34173736463127788[198] = 0;
   out_34173736463127788[199] = 0;
   out_34173736463127788[200] = 0;
   out_34173736463127788[201] = 0;
   out_34173736463127788[202] = 0;
   out_34173736463127788[203] = 0;
   out_34173736463127788[204] = 0;
   out_34173736463127788[205] = 0;
   out_34173736463127788[206] = 0;
   out_34173736463127788[207] = 0;
   out_34173736463127788[208] = 0;
   out_34173736463127788[209] = 1;
   out_34173736463127788[210] = 0;
   out_34173736463127788[211] = 0;
   out_34173736463127788[212] = 0;
   out_34173736463127788[213] = 0;
   out_34173736463127788[214] = 0;
   out_34173736463127788[215] = 0;
   out_34173736463127788[216] = 0;
   out_34173736463127788[217] = 0;
   out_34173736463127788[218] = 0;
   out_34173736463127788[219] = 0;
   out_34173736463127788[220] = 0;
   out_34173736463127788[221] = 0;
   out_34173736463127788[222] = 0;
   out_34173736463127788[223] = 0;
   out_34173736463127788[224] = 0;
   out_34173736463127788[225] = 0;
   out_34173736463127788[226] = 0;
   out_34173736463127788[227] = 0;
   out_34173736463127788[228] = 1;
   out_34173736463127788[229] = 0;
   out_34173736463127788[230] = 0;
   out_34173736463127788[231] = 0;
   out_34173736463127788[232] = 0;
   out_34173736463127788[233] = 0;
   out_34173736463127788[234] = 0;
   out_34173736463127788[235] = 0;
   out_34173736463127788[236] = 0;
   out_34173736463127788[237] = 0;
   out_34173736463127788[238] = 0;
   out_34173736463127788[239] = 0;
   out_34173736463127788[240] = 0;
   out_34173736463127788[241] = 0;
   out_34173736463127788[242] = 0;
   out_34173736463127788[243] = 0;
   out_34173736463127788[244] = 0;
   out_34173736463127788[245] = 0;
   out_34173736463127788[246] = 0;
   out_34173736463127788[247] = 1;
   out_34173736463127788[248] = 0;
   out_34173736463127788[249] = 0;
   out_34173736463127788[250] = 0;
   out_34173736463127788[251] = 0;
   out_34173736463127788[252] = 0;
   out_34173736463127788[253] = 0;
   out_34173736463127788[254] = 0;
   out_34173736463127788[255] = 0;
   out_34173736463127788[256] = 0;
   out_34173736463127788[257] = 0;
   out_34173736463127788[258] = 0;
   out_34173736463127788[259] = 0;
   out_34173736463127788[260] = 0;
   out_34173736463127788[261] = 0;
   out_34173736463127788[262] = 0;
   out_34173736463127788[263] = 0;
   out_34173736463127788[264] = 0;
   out_34173736463127788[265] = 0;
   out_34173736463127788[266] = 1;
   out_34173736463127788[267] = 0;
   out_34173736463127788[268] = 0;
   out_34173736463127788[269] = 0;
   out_34173736463127788[270] = 0;
   out_34173736463127788[271] = 0;
   out_34173736463127788[272] = 0;
   out_34173736463127788[273] = 0;
   out_34173736463127788[274] = 0;
   out_34173736463127788[275] = 0;
   out_34173736463127788[276] = 0;
   out_34173736463127788[277] = 0;
   out_34173736463127788[278] = 0;
   out_34173736463127788[279] = 0;
   out_34173736463127788[280] = 0;
   out_34173736463127788[281] = 0;
   out_34173736463127788[282] = 0;
   out_34173736463127788[283] = 0;
   out_34173736463127788[284] = 0;
   out_34173736463127788[285] = 1;
   out_34173736463127788[286] = 0;
   out_34173736463127788[287] = 0;
   out_34173736463127788[288] = 0;
   out_34173736463127788[289] = 0;
   out_34173736463127788[290] = 0;
   out_34173736463127788[291] = 0;
   out_34173736463127788[292] = 0;
   out_34173736463127788[293] = 0;
   out_34173736463127788[294] = 0;
   out_34173736463127788[295] = 0;
   out_34173736463127788[296] = 0;
   out_34173736463127788[297] = 0;
   out_34173736463127788[298] = 0;
   out_34173736463127788[299] = 0;
   out_34173736463127788[300] = 0;
   out_34173736463127788[301] = 0;
   out_34173736463127788[302] = 0;
   out_34173736463127788[303] = 0;
   out_34173736463127788[304] = 1;
   out_34173736463127788[305] = 0;
   out_34173736463127788[306] = 0;
   out_34173736463127788[307] = 0;
   out_34173736463127788[308] = 0;
   out_34173736463127788[309] = 0;
   out_34173736463127788[310] = 0;
   out_34173736463127788[311] = 0;
   out_34173736463127788[312] = 0;
   out_34173736463127788[313] = 0;
   out_34173736463127788[314] = 0;
   out_34173736463127788[315] = 0;
   out_34173736463127788[316] = 0;
   out_34173736463127788[317] = 0;
   out_34173736463127788[318] = 0;
   out_34173736463127788[319] = 0;
   out_34173736463127788[320] = 0;
   out_34173736463127788[321] = 0;
   out_34173736463127788[322] = 0;
   out_34173736463127788[323] = 1;
}
void h_4(double *state, double *unused, double *out_2002613913278012792) {
   out_2002613913278012792[0] = state[6] + state[9];
   out_2002613913278012792[1] = state[7] + state[10];
   out_2002613913278012792[2] = state[8] + state[11];
}
void H_4(double *state, double *unused, double *out_3513233949783122722) {
   out_3513233949783122722[0] = 0;
   out_3513233949783122722[1] = 0;
   out_3513233949783122722[2] = 0;
   out_3513233949783122722[3] = 0;
   out_3513233949783122722[4] = 0;
   out_3513233949783122722[5] = 0;
   out_3513233949783122722[6] = 1;
   out_3513233949783122722[7] = 0;
   out_3513233949783122722[8] = 0;
   out_3513233949783122722[9] = 1;
   out_3513233949783122722[10] = 0;
   out_3513233949783122722[11] = 0;
   out_3513233949783122722[12] = 0;
   out_3513233949783122722[13] = 0;
   out_3513233949783122722[14] = 0;
   out_3513233949783122722[15] = 0;
   out_3513233949783122722[16] = 0;
   out_3513233949783122722[17] = 0;
   out_3513233949783122722[18] = 0;
   out_3513233949783122722[19] = 0;
   out_3513233949783122722[20] = 0;
   out_3513233949783122722[21] = 0;
   out_3513233949783122722[22] = 0;
   out_3513233949783122722[23] = 0;
   out_3513233949783122722[24] = 0;
   out_3513233949783122722[25] = 1;
   out_3513233949783122722[26] = 0;
   out_3513233949783122722[27] = 0;
   out_3513233949783122722[28] = 1;
   out_3513233949783122722[29] = 0;
   out_3513233949783122722[30] = 0;
   out_3513233949783122722[31] = 0;
   out_3513233949783122722[32] = 0;
   out_3513233949783122722[33] = 0;
   out_3513233949783122722[34] = 0;
   out_3513233949783122722[35] = 0;
   out_3513233949783122722[36] = 0;
   out_3513233949783122722[37] = 0;
   out_3513233949783122722[38] = 0;
   out_3513233949783122722[39] = 0;
   out_3513233949783122722[40] = 0;
   out_3513233949783122722[41] = 0;
   out_3513233949783122722[42] = 0;
   out_3513233949783122722[43] = 0;
   out_3513233949783122722[44] = 1;
   out_3513233949783122722[45] = 0;
   out_3513233949783122722[46] = 0;
   out_3513233949783122722[47] = 1;
   out_3513233949783122722[48] = 0;
   out_3513233949783122722[49] = 0;
   out_3513233949783122722[50] = 0;
   out_3513233949783122722[51] = 0;
   out_3513233949783122722[52] = 0;
   out_3513233949783122722[53] = 0;
}
void h_10(double *state, double *unused, double *out_1180948231547511611) {
   out_1180948231547511611[0] = 9.8100000000000005*sin(state[1]) - state[4]*state[8] + state[5]*state[7] + state[12] + state[15];
   out_1180948231547511611[1] = -9.8100000000000005*sin(state[0])*cos(state[1]) + state[3]*state[8] - state[5]*state[6] + state[13] + state[16];
   out_1180948231547511611[2] = -9.8100000000000005*cos(state[0])*cos(state[1]) - state[3]*state[7] + state[4]*state[6] + state[14] + state[17];
}
void H_10(double *state, double *unused, double *out_6026771430940262821) {
   out_6026771430940262821[0] = 0;
   out_6026771430940262821[1] = 9.8100000000000005*cos(state[1]);
   out_6026771430940262821[2] = 0;
   out_6026771430940262821[3] = 0;
   out_6026771430940262821[4] = -state[8];
   out_6026771430940262821[5] = state[7];
   out_6026771430940262821[6] = 0;
   out_6026771430940262821[7] = state[5];
   out_6026771430940262821[8] = -state[4];
   out_6026771430940262821[9] = 0;
   out_6026771430940262821[10] = 0;
   out_6026771430940262821[11] = 0;
   out_6026771430940262821[12] = 1;
   out_6026771430940262821[13] = 0;
   out_6026771430940262821[14] = 0;
   out_6026771430940262821[15] = 1;
   out_6026771430940262821[16] = 0;
   out_6026771430940262821[17] = 0;
   out_6026771430940262821[18] = -9.8100000000000005*cos(state[0])*cos(state[1]);
   out_6026771430940262821[19] = 9.8100000000000005*sin(state[0])*sin(state[1]);
   out_6026771430940262821[20] = 0;
   out_6026771430940262821[21] = state[8];
   out_6026771430940262821[22] = 0;
   out_6026771430940262821[23] = -state[6];
   out_6026771430940262821[24] = -state[5];
   out_6026771430940262821[25] = 0;
   out_6026771430940262821[26] = state[3];
   out_6026771430940262821[27] = 0;
   out_6026771430940262821[28] = 0;
   out_6026771430940262821[29] = 0;
   out_6026771430940262821[30] = 0;
   out_6026771430940262821[31] = 1;
   out_6026771430940262821[32] = 0;
   out_6026771430940262821[33] = 0;
   out_6026771430940262821[34] = 1;
   out_6026771430940262821[35] = 0;
   out_6026771430940262821[36] = 9.8100000000000005*sin(state[0])*cos(state[1]);
   out_6026771430940262821[37] = 9.8100000000000005*sin(state[1])*cos(state[0]);
   out_6026771430940262821[38] = 0;
   out_6026771430940262821[39] = -state[7];
   out_6026771430940262821[40] = state[6];
   out_6026771430940262821[41] = 0;
   out_6026771430940262821[42] = state[4];
   out_6026771430940262821[43] = -state[3];
   out_6026771430940262821[44] = 0;
   out_6026771430940262821[45] = 0;
   out_6026771430940262821[46] = 0;
   out_6026771430940262821[47] = 0;
   out_6026771430940262821[48] = 0;
   out_6026771430940262821[49] = 0;
   out_6026771430940262821[50] = 1;
   out_6026771430940262821[51] = 0;
   out_6026771430940262821[52] = 0;
   out_6026771430940262821[53] = 1;
}
void h_13(double *state, double *unused, double *out_6113349544836317806) {
   out_6113349544836317806[0] = state[3];
   out_6113349544836317806[1] = state[4];
   out_6113349544836317806[2] = state[5];
}
void H_13(double *state, double *unused, double *out_7322878915609727965) {
   out_7322878915609727965[0] = 0;
   out_7322878915609727965[1] = 0;
   out_7322878915609727965[2] = 0;
   out_7322878915609727965[3] = 1;
   out_7322878915609727965[4] = 0;
   out_7322878915609727965[5] = 0;
   out_7322878915609727965[6] = 0;
   out_7322878915609727965[7] = 0;
   out_7322878915609727965[8] = 0;
   out_7322878915609727965[9] = 0;
   out_7322878915609727965[10] = 0;
   out_7322878915609727965[11] = 0;
   out_7322878915609727965[12] = 0;
   out_7322878915609727965[13] = 0;
   out_7322878915609727965[14] = 0;
   out_7322878915609727965[15] = 0;
   out_7322878915609727965[16] = 0;
   out_7322878915609727965[17] = 0;
   out_7322878915609727965[18] = 0;
   out_7322878915609727965[19] = 0;
   out_7322878915609727965[20] = 0;
   out_7322878915609727965[21] = 0;
   out_7322878915609727965[22] = 1;
   out_7322878915609727965[23] = 0;
   out_7322878915609727965[24] = 0;
   out_7322878915609727965[25] = 0;
   out_7322878915609727965[26] = 0;
   out_7322878915609727965[27] = 0;
   out_7322878915609727965[28] = 0;
   out_7322878915609727965[29] = 0;
   out_7322878915609727965[30] = 0;
   out_7322878915609727965[31] = 0;
   out_7322878915609727965[32] = 0;
   out_7322878915609727965[33] = 0;
   out_7322878915609727965[34] = 0;
   out_7322878915609727965[35] = 0;
   out_7322878915609727965[36] = 0;
   out_7322878915609727965[37] = 0;
   out_7322878915609727965[38] = 0;
   out_7322878915609727965[39] = 0;
   out_7322878915609727965[40] = 0;
   out_7322878915609727965[41] = 1;
   out_7322878915609727965[42] = 0;
   out_7322878915609727965[43] = 0;
   out_7322878915609727965[44] = 0;
   out_7322878915609727965[45] = 0;
   out_7322878915609727965[46] = 0;
   out_7322878915609727965[47] = 0;
   out_7322878915609727965[48] = 0;
   out_7322878915609727965[49] = 0;
   out_7322878915609727965[50] = 0;
   out_7322878915609727965[51] = 0;
   out_7322878915609727965[52] = 0;
   out_7322878915609727965[53] = 0;
}
void h_14(double *state, double *unused, double *out_1125648407493871551) {
   out_1125648407493871551[0] = state[6];
   out_1125648407493871551[1] = state[7];
   out_1125648407493871551[2] = state[8];
}
void H_14(double *state, double *unused, double *out_430445517487750426) {
   out_430445517487750426[0] = 0;
   out_430445517487750426[1] = 0;
   out_430445517487750426[2] = 0;
   out_430445517487750426[3] = 0;
   out_430445517487750426[4] = 0;
   out_430445517487750426[5] = 0;
   out_430445517487750426[6] = 1;
   out_430445517487750426[7] = 0;
   out_430445517487750426[8] = 0;
   out_430445517487750426[9] = 0;
   out_430445517487750426[10] = 0;
   out_430445517487750426[11] = 0;
   out_430445517487750426[12] = 0;
   out_430445517487750426[13] = 0;
   out_430445517487750426[14] = 0;
   out_430445517487750426[15] = 0;
   out_430445517487750426[16] = 0;
   out_430445517487750426[17] = 0;
   out_430445517487750426[18] = 0;
   out_430445517487750426[19] = 0;
   out_430445517487750426[20] = 0;
   out_430445517487750426[21] = 0;
   out_430445517487750426[22] = 0;
   out_430445517487750426[23] = 0;
   out_430445517487750426[24] = 0;
   out_430445517487750426[25] = 1;
   out_430445517487750426[26] = 0;
   out_430445517487750426[27] = 0;
   out_430445517487750426[28] = 0;
   out_430445517487750426[29] = 0;
   out_430445517487750426[30] = 0;
   out_430445517487750426[31] = 0;
   out_430445517487750426[32] = 0;
   out_430445517487750426[33] = 0;
   out_430445517487750426[34] = 0;
   out_430445517487750426[35] = 0;
   out_430445517487750426[36] = 0;
   out_430445517487750426[37] = 0;
   out_430445517487750426[38] = 0;
   out_430445517487750426[39] = 0;
   out_430445517487750426[40] = 0;
   out_430445517487750426[41] = 0;
   out_430445517487750426[42] = 0;
   out_430445517487750426[43] = 0;
   out_430445517487750426[44] = 1;
   out_430445517487750426[45] = 0;
   out_430445517487750426[46] = 0;
   out_430445517487750426[47] = 0;
   out_430445517487750426[48] = 0;
   out_430445517487750426[49] = 0;
   out_430445517487750426[50] = 0;
   out_430445517487750426[51] = 0;
   out_430445517487750426[52] = 0;
   out_430445517487750426[53] = 0;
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

void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_4, H_4, NULL, in_z, in_R, in_ea, MAHA_THRESH_4);
}
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_10, H_10, NULL, in_z, in_R, in_ea, MAHA_THRESH_10);
}
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_13, H_13, NULL, in_z, in_R, in_ea, MAHA_THRESH_13);
}
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<3, 3, 0>(in_x, in_P, h_14, H_14, NULL, in_z, in_R, in_ea, MAHA_THRESH_14);
}
void pose_err_fun(double *nom_x, double *delta_x, double *out_7908601092820935346) {
  err_fun(nom_x, delta_x, out_7908601092820935346);
}
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_1400288437507214838) {
  inv_err_fun(nom_x, true_x, out_1400288437507214838);
}
void pose_H_mod_fun(double *state, double *out_6713643850884592746) {
  H_mod_fun(state, out_6713643850884592746);
}
void pose_f_fun(double *state, double dt, double *out_1561536200115743870) {
  f_fun(state,  dt, out_1561536200115743870);
}
void pose_F_fun(double *state, double dt, double *out_34173736463127788) {
  F_fun(state,  dt, out_34173736463127788);
}
void pose_h_4(double *state, double *unused, double *out_2002613913278012792) {
  h_4(state, unused, out_2002613913278012792);
}
void pose_H_4(double *state, double *unused, double *out_3513233949783122722) {
  H_4(state, unused, out_3513233949783122722);
}
void pose_h_10(double *state, double *unused, double *out_1180948231547511611) {
  h_10(state, unused, out_1180948231547511611);
}
void pose_H_10(double *state, double *unused, double *out_6026771430940262821) {
  H_10(state, unused, out_6026771430940262821);
}
void pose_h_13(double *state, double *unused, double *out_6113349544836317806) {
  h_13(state, unused, out_6113349544836317806);
}
void pose_H_13(double *state, double *unused, double *out_7322878915609727965) {
  H_13(state, unused, out_7322878915609727965);
}
void pose_h_14(double *state, double *unused, double *out_1125648407493871551) {
  h_14(state, unused, out_1125648407493871551);
}
void pose_H_14(double *state, double *unused, double *out_430445517487750426) {
  H_14(state, unused, out_430445517487750426);
}
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
}

const EKF pose = {
  .name = "pose",
  .kinds = { 4, 10, 13, 14 },
  .feature_kinds = {  },
  .f_fun = pose_f_fun,
  .F_fun = pose_F_fun,
  .err_fun = pose_err_fun,
  .inv_err_fun = pose_inv_err_fun,
  .H_mod_fun = pose_H_mod_fun,
  .predict = pose_predict,
  .hs = {
    { 4, pose_h_4 },
    { 10, pose_h_10 },
    { 13, pose_h_13 },
    { 14, pose_h_14 },
  },
  .Hs = {
    { 4, pose_H_4 },
    { 10, pose_H_10 },
    { 13, pose_H_13 },
    { 14, pose_H_14 },
  },
  .updates = {
    { 4, pose_update_4 },
    { 10, pose_update_10 },
    { 13, pose_update_13 },
    { 14, pose_update_14 },
  },
  .Hes = {
  },
  .sets = {
  },
  .extra_routines = {
  },
};

ekf_lib_init(pose)
