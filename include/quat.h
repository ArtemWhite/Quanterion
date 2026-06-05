#ifndef QUAT_H
#define QUAT_H

#define _USE_MATH_DEFINES
#include <cmath>
#include <cstring>

struct vector3_t
{
	float x, y, z;
};

struct Matrix3x3
{
	float m[9];
};

struct Matrix4x4
{
	float m[16];
};

class Quat
{
  private:
	struct
	{
		float b, c, d, a;
	} components;

  public:
	Quat(float a = 0.0f, float b = 0.0f, float c = 0.0f, float d = 0.0f);
	Quat(float angle, bool is_radians, vector3_t axis);

	Quat normalized() const;

	float* data();
	Matrix3x3 rotation_matrix() const;
	explicit Quat(const Matrix3x3& mat);
	Matrix4x4 matrix() const;
	float norm() const;
	Quat inverse() const;
	Quat conjugate() const;

	Quat operator~() const;
	explicit operator float() const;
	Quat& operator+=(const Quat& rhs);
	Quat operator+(const Quat& rhs) const;
	Quat& operator-=(const Quat& rhs);
	Quat operator-(const Quat& rhs) const;
	Quat& operator*=(const Quat& rhs);
	Quat operator*(const Quat& rhs) const;
	bool operator==(const Quat& rhs) const;
	bool operator!=(const Quat& rhs) const;

	friend Quat operator*(float scalar, const Quat& q);
	friend vector3_t operator*(const Quat& q, const vector3_t& vec);
};

#endif
