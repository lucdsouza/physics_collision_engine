#include "vec/Vec2.hpp"
#include <cmath>


Vec2::Vec2(float x, float y) : _x(x), _y(y){}

Vec2 Vec2::operator+(const Vec2& other)const{
    return Vec2(_x + other._x, _y + other._y);
}
Vec2 Vec2::operator-(const Vec2& other)const{
    return Vec2(_x - other._x, _y - other._y);
}
Vec2 Vec2::operator*(float escalar)const{
    return Vec2(_x*escalar, _y*escalar);
}
Vec2 Vec2::operator/(float escalar)const{
    return Vec2(_x / escalar, _y /escalar);
}

bool Vec2::operator==(const Vec2& other) const {
    return (this->get_x() == other.get_x())
            && (this->get_y() == other.get_y());
}

std::ostream& operator<<(std::ostream& os, const Vec2& v){
    os<<"("<< v._x <<","<< v._y <<")";
    return os;  
}

float Vec2::get_x()const{
    return _x;
}
float Vec2::get_y()const{
    return _y;
}
float Vec2::get_magnitude()const{
    return std::sqrt(_x*_x + _y*_y);
}
void Vec2::set_xy(float x, float y){
    this->_x = x;
    this->_y = y;
}
void Vec2::set_x(float x){
    this->_x = x;
}
void Vec2::set_y(float y){
    this->_y = y;
}
Vec2 Vec2::copy() const{
    return Vec2(_x, _y);
}
void Vec2::add(const Vec2& other){
    _x += other._x;
    _y += other._y;
};


void Vec2::sub(const Vec2& other){
    _x -= other._x;
    _y -= other._y;
}
void Vec2::mul(float escalar){
    _x *= escalar;
    _y *= escalar;
}
void Vec2::div(float escalar){
    if(escalar!= 0){
    _x /= escalar;
    _y /= escalar;
    }
}
float Vec2::get_squared_distance(const Vec2& other) const {
    float dx = _x - other._x;  
    float dy = _y - other._y;
    return dx * dx + dy * dy;
}
float Vec2::get_euclidean_distance(const Vec2& other) const {
    return std::sqrt(get_squared_distance(other));
}
Vec2 Vec2::get_normal() const {
    float mag = get_magnitude();
    if(mag == 0)return Vec2(0,0);
    return Vec2(_x / mag, _y /mag);
}
float Vec2::get_dot(const Vec2& other) const {
    return _x * other._x + _y*other._y;
}
