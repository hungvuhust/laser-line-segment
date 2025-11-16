/*
written by nanaki ghm
laser_line_extraction

*/

#ifndef _LINE_FEATURE_H_
#define _LINE_FEATURE_H_

#include <laserline/fstruct.h>
#include <iostream>
#include <stdio.h>
#include <math.h>

// Những module này có thể được bao gồm bằng file header math.h của riêng bạn
////Định nghĩa macro
#define PI          3.1415926535898
#define t(a)        a* PI / 180  // Chuyển đổi độ sang radian
//Định nghĩa module nhận dạng
#define threshold_a 6  // Hệ số phân cụm
#define distance(a1, a2, b1, b2)                                               \
  sqrt((a1 - b1) * (a1 - b1) + (a2 - b2) * (a2 - b2))
#define max(a, b) a > b ? a : b

namespace line_feature {

class LineFeature {
public:
  LineFeature();
  //
  ~LineFeature();
  // Khai báo các hàm con
  // Thiết lập bearing, chỉ cần thiết lập một lần
  void setCosSinData(const std::vector<double>&,
                     const std::vector<double>&,
                     const std::vector<double>&,
                     const std::vector<unsigned int>&);
  // Thiết lập range, cần truyền thông điệp range mỗi lần, thực hiện trong hàm
  // callback của hàm đầu vào chính
  void setRangeData(const std::vector<double>&);
  // Trả về kết quả phân đoạn đường thẳng
  void extractLines(std::vector<line>&, std::vector<gline>&);
  // Thiết lập tham số
  void set_angle_increment(double);
  void set_angle_start(double);
  void set_least_threshold(double);
  void set_min_line_length(double);
  void set_predict_distance(double);
  void set_min_line_points(unsigned int);
  void set_seed_line_points(unsigned int);

private:
  // Hàm con phát hiện điểm hạt giống, phân cụm vật cản
  //  bool detectseed(PoinT );
  // Phát hiện vật cản, phát triển vùng
  //  int regiongrow(int);
  // Giải phương trình đường thẳng thông qua chỉ mục đầu và cuối của dữ liệu
  // laser
  least leastsquare(int, int, int);
  // Phát hiện đường thẳng hạt giống
  bool  detectline(const int, const int);
  // Khôi phục toàn bộ đường thẳng thông qua đường thẳng hạt giống, và xác định
  // cuối cùng
  int   detectfulline(const int);
  // Sắp xếp toàn bộ đường thẳng
  void  cleanline();
  // Xóa các đoạn thẳng ngắn hơn ngưỡng độ dài
  bool  delete_short_line(const int, const int);
  //
  void  generate(std::vector<gline>& temp_line2);

private:
  CSdata                    cs_data_;
  Rangedata                 range_data_;
  Params                    params_;
  std::vector<unsigned int> point_num_;
  // Thông tin cấu trúc đoạn thẳng
  std::vector<line>         m_line;
  // Biến trung gian truyền cho việc fitting đường thẳng, đã đặt làm biến toàn
  // cục
  least                     m_least;
  // Biến trung gian cho việc fitting
  double                    mid1;
  double                    mid2;
  double                    mid3;
  double                    mid4;
  double                    mid5;
};

}  // namespace line_feature
#endif
