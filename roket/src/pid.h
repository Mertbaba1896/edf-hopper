// Basit PID denetleyici.
//   P: hata ne kadar büyükse o kadar düzelt
//   I: küçük ama sürekli kalan hatayı zamanla düzelt (ör. ağırlık merkezi kaymışsa)
//   D: hızlı dönüşü frenle (salınımı önler). Türevi jiroskoptan direkt alıyoruz.
#pragma once

class Pid {
 public:
  Pid(float kp, float ki, float kd, float i_limit)
      : kp_(kp), ki_(ki), kd_(kd), i_limit_(i_limit) {}

  // error = hedef - ölçülen, rate = ölçülen değerin değişim hızı
  float update(float error, float rate, float dt, bool integrate) {
    if (integrate) {
      integral_ += error * ki_ * dt;
      if (integral_ > i_limit_) integral_ = i_limit_;
      if (integral_ < -i_limit_) integral_ = -i_limit_;
    }
    return kp_ * error + integral_ - kd_ * rate;
  }

  void reset() { integral_ = 0; }

 private:
  float kp_, ki_, kd_, i_limit_;
  float integral_ = 0;
};
