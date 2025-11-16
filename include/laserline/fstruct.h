#ifndef _FSTRUCH_H_
#define _FSTRUCH_H_

#include <vector>
#include <iostream>
#include <string.h>
#include <stdio.h>
#include <math.h>

#define PI   3.1415926535898
#define t(a) a* PI / 180  //Chuyển đổi độ sang radian

#define threshold_a 6  //Hệ số phân cụm
#define distance_point(a1, a2, b1, b2)                                         \
  sqrt((a1 - b1) * (a1 - b1) + (a2 - b2) * (a2 - b2))
#define max(a, b) a > b ? a : b
#define min(a, b) a < b ? a : b

//Thông tin điểm

typedef struct _POINT {
  double x;
  double y;
} POINT;

typedef struct _CSData {
  std::vector<unsigned int> index;      //Giá trị chỉ mục
  std::vector<double>       bearings;   //Góc
  std::vector<double>       cos_value;  //Giá trị cosine
  std::vector<double>       sin_value;  //Giá trị sine
} CSdata;

typedef struct _RangeData {
  std::vector<double> ranges;  //Giá trị khoảng cách
  std::vector<double> xs;      //Tọa độ x
  std::vector<double> ys;      //Tọa độ y
} Rangedata;

//Tham số, đọc từ file launch
typedef struct _Params {
  double angle_increment;        //Độ tăng góc
  double angle_start;            //Góc ban đầu
  double least_thresh;           //Ngưỡng fitting trực giao
  double min_line_length;        //Khoảng cách tối thiểu của đoạn thẳng fitting
  double predict_distance;       //Ngưỡng khoảng cách giữa điểm thực và điểm dự đoán
  unsigned int min_line_points;  //Số điểm laser tối thiểu trên một đoạn thẳng
  unsigned int seed_line_points;  //Số điểm laser trong đoạn thẳng hạt giống
} Params;

typedef struct _word_params {
  double _role;
  double _theta_one;
  double _theta_two;
} word_params;

typedef struct _signal_params {
  double distance_signal;
} signal_params;

//Cấu trúc thông tin đoạn thẳng
typedef struct _line {
  double a;  //Tham số đường thẳng
  double b;
  double c;
  int    left;  //Phạm vi đường thẳng
  int    right;
  POINT  p1;
  POINT  p2;
  bool   inte[2];
} line;

//Cấu trúc phương trình đường thẳng
typedef struct _least {
  double a;
  double b;
  double c;
} least;

//}

typedef struct _point {
  double role;
  double theta;
  double m_x;
  double m_y;
  double distance;
  double m_gradient;
  bool   flag;
} PoinT;

typedef struct _generate_line {
  // first point
  double x1;
  double y1;
  // end point
  double x2;
  double y2;
} gline;

typedef struct _signal {
  double _angle1_radian;
  double _angle2_radian;
  double _angle1_degree;
  double _angle2_degree;
  double _role;
} Signal;

typedef struct _feature_point {
  POINT  _point;
  double _angle;
} featurepoint;

typedef struct _keyword {
  int              _index_role;
  int              _index_theta_one;
  int              _index_theta_two;
  std::vector<int> _frame_index;
} keyword;

#endif
