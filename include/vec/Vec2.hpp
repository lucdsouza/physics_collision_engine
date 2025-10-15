#ifndef INCLUDE_VEC_VEC2_H
#define INCLUDE_VEC_VEC2_H

  
#include <iostream>
#include <string>  


class Vec2{
private:
    float _x, _y;


public:
    Vec2(float x=0, float y=0);

    Vec2 operator+(const Vec2& other) const;
    Vec2 operator-(const Vec2& other) const;
    Vec2 operator*(float escalar) const;
    Vec2 operator/(float escalar) const;
    bool operator==(const Vec2& other) const;
    friend std::ostream& operator<<(std::ostream& os, const Vec2& v);

    float get_x() const;
    float get_y() const;
    float get_magnitude() const;

    void set_xy(float x, float y);
    void set_x(float x);
    void set_y(float y);

    Vec2 copy()const;

    void add(const Vec2& other);
    void sub(const Vec2& other);
    void mul(float escalar);
    void div(float escalar);

    float get_squared_distance(const Vec2& other) const;
    float get_euclidean_distance(const Vec2& other) const;

    Vec2 get_normal() const;

    float get_dot(const Vec2& other) const;
};

#endif
