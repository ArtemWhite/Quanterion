#include "../include/quat.h"

Quat::Quat(float a, float b, float c, float d) : components{ b, c, d, a } {}

Quat::Quat(float angle, bool is_radians, vector3_t axis)
{
	float len = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
	if (len == 0.0f)
	{
		components = { 0.0f, 0.0f, 0.0f, 1.0f };
		return;
	}
	len = sqrtf(len);
	axis.x /= len;
	axis.y /= len;
	axis.z /= len;

	float theta = is_radians ? angle : angle * M_PI / 180.0f;
	theta /= 2.0f;
	float sin_theta = sinf(theta);

	components.a = cosf(theta);
	components.b = axis.x * sin_theta;
	components.c = axis.y * sin_theta;
	components.d = axis.z * sin_theta;
}

float Quat::norm() const
{
	return sqrtf(components.b * components.b + components.c * components.c + components.d * components.d +
				 components.a * components.a);
}

Quat Quat::normalized() const
{
	float n = norm();
	if (n == 0.0f)
	{
		return Quat(1.0f, 0.0f, 0.0f, 0.0f);
	}

	return Quat(components.a / n, components.b / n, components.c / n, components.d / n);
}

float* Quat::data()
{
	return &components.b;
}

Matrix3x3 Quat::rotation_matrix() const
{
	Matrix3x3 mat = { 0 };
	float norm = static_cast< float >(*this);
	if (norm == 0.0f)
	{
		mat.m[0] = mat.m[4] = mat.m[8] = 1.0f;
		return mat;
	}
	float inv_norm = 1.0f / norm;
	float w = components.a * inv_norm, x = components.b * inv_norm, y = components.c * inv_norm, z = components.d * inv_norm;

	mat.m[0] = 1 - 2 * y * y - 2 * z * z;
	mat.m[1] = 2 * x * y - 2 * z * w;
	mat.m[2] = 2 * x * z + 2 * y * w;
	mat.m[3] = 2 * x * y + 2 * z * w;
	mat.m[4] = 1 - 2 * x * x - 2 * z * z;
	mat.m[5] = 2 * y * z - 2 * x * w;
	mat.m[6] = 2 * x * z - 2 * y * w;
	mat.m[7] = 2 * y * z + 2 * x * w;
	mat.m[8] = 1 - 2 * x * x - 2 * y * y;
	return mat;
}

Quat::Quat(const Matrix3x3& mat)
{
	float trace = mat.m[0] + mat.m[4] + mat.m[8];
	if (trace > 0)
	{
		float s = 0.5f / sqrtf(trace + 1.0f);
		components.a = 0.25f / s;
		components.b = (mat.m[7] - mat.m[5]) * s;
		components.c = (mat.m[2] - mat.m[6]) * s;
		components.d = (mat.m[3] - mat.m[1]) * s;
	}
	else
	{
		if (mat.m[0] > mat.m[4] && mat.m[0] > mat.m[8])
		{
			float s = 2.0f * sqrtf(1.0f + mat.m[0] - mat.m[4] - mat.m[8]);
			components.a = (mat.m[7] - mat.m[5]) / s;
			components.b = 0.25f * s;
			components.c = (mat.m[1] + mat.m[3]) / s;
			components.d = (mat.m[2] + mat.m[6]) / s;
		}
		else if (mat.m[4] > mat.m[8])
		{
			float s = 2.0f * sqrtf(1.0f + mat.m[4] - mat.m[0] - mat.m[8]);
			components.a = (mat.m[2] - mat.m[6]) / s;
			components.b = (mat.m[1] + mat.m[3]) / s;
			components.c = 0.25f * s;
			components.d = (mat.m[5] + mat.m[7]) / s;
		}
		else
		{
			float s = 2.0f * sqrtf(1.0f + mat.m[8] - mat.m[0] - mat.m[4]);
			components.a = (mat.m[3] - mat.m[1]) / s;
			components.b = (mat.m[2] + mat.m[6]) / s;
			components.c = (mat.m[5] + mat.m[7]) / s;
			components.d = 0.25f * s;
		}
	}
	*this = this->normalized();
}

Matrix4x4 Quat::matrix() const
{
	float w = components.a, x = components.b, y = components.c, z = components.d;
	return Matrix4x4{
		1 - 2 * y * y - 2 * z * z,
		2 * x * y - 2 * z * w,
		2 * x * z + 2 * y * w,
		0,
		2 * x * y + 2 * z * w,
		1 - 2 * x * x - 2 * z * z,
		2 * y * z - 2 * x * w,
		0,
		2 * x * z - 2 * y * w,
		2 * y * z + 2 * x * w,
		1 - 2 * x * x - 2 * y * y,
		0,
		0,
		0,
		0,
		1
	};
}

Quat Quat::inverse() const
{
	float n = norm();
	if (n == 0.0f)
	{
		return Quat(0.0f, 0.0f, 0.0f, 0.0f);
	}
	float inv_norm_sq = 1.0f / (n * n);
	return Quat(components.a * inv_norm_sq, -components.b * inv_norm_sq, -components.c * inv_norm_sq, -components.d * inv_norm_sq);
}

Quat Quat::operator~() const
{
	return Quat(components.a, -components.b, -components.c, -components.d);
}

Quat::operator float() const
{
	return sqrtf(components.a * components.a + components.b * components.b + components.c * components.c +
				 components.d * components.d);
}

Quat& Quat::operator+=(const Quat& rhs)
{
	components.a += rhs.components.a;
	components.b += rhs.components.b;
	components.c += rhs.components.c;
	components.d += rhs.components.d;
	return *this;
}

Quat Quat::operator+(const Quat& rhs) const
{
	return Quat(*this) += rhs;
}

Quat& Quat::operator*=(const Quat& rhs)
{
	float w1 = components.a;
	float x1 = components.b;
	float y1 = components.c;
	float z1 = components.d;

	float w2 = rhs.components.a;
	float x2 = rhs.components.b;
	float y2 = rhs.components.c;
	float z2 = rhs.components.d;

	components.a = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2;
	components.b = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2;
	components.c = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2;
	components.d = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2;

	return *this;
}

Quat Quat::conjugate() const
{
	return Quat(components.a, -components.b, -components.c, -components.d);
}

Quat Quat::operator*(const Quat& rhs) const
{
	return Quat(*this) *= rhs;
}

bool Quat::operator==(const Quat& rhs) const
{
	return components.a == rhs.components.a && components.b == rhs.components.b && components.c == rhs.components.c &&
		   components.d == rhs.components.d;
}

bool Quat::operator!=(const Quat& rhs) const
{
	return !(*this == rhs);
}

Quat operator*(float scalar, const Quat& q)
{
	return Quat(q.components.a * scalar, q.components.b * scalar, q.components.c * scalar, q.components.d * scalar);
}

vector3_t operator*(const Quat& q, const vector3_t& vec)
{
	Quat vec_quat(0.0f, vec.x, vec.y, vec.z);
	Quat q_conj = q.conjugate();
	Quat temp = q * vec_quat;
	Quat rotated = temp * q_conj;
	return { rotated.components.b, rotated.components.c, rotated.components.d };
}

Quat& Quat::operator-=(const Quat& rhs)
{
	components.a -= rhs.components.a;
	components.b -= rhs.components.b;
	components.c -= rhs.components.c;
	components.d -= rhs.components.d;
	return *this;
}

Quat Quat::operator-(const Quat& rhs) const
{
	return Quat(*this) -= rhs;
}
