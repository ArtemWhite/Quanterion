#include "quat.h"

#include <gtest/gtest.h>

const float EPSILON = 2e-6f;

TEST(ctor, zeros)
{
	float expected[4]{ 0, 0, 0, 0 };
	EXPECT_EQ(0, std::memcmp(Quat(0, 0, 0, 0).data(), expected, 4 * sizeof(float)));
}

TEST(QuatConstructors, Default)
{
	Quat q;
	EXPECT_NEAR(q.data()[0], 0.0f, EPSILON);
	EXPECT_NEAR(q.data()[1], 0.0f, EPSILON);
	EXPECT_NEAR(q.data()[2], 0.0f, EPSILON);
	EXPECT_NEAR(q.data()[3], 0.0f, EPSILON);
}

TEST(QuatConstructors, FromComponents)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	EXPECT_NEAR(q.data()[3], 1.0f, EPSILON);
	EXPECT_NEAR(q.data()[0], 2.0f, EPSILON);
	EXPECT_NEAR(q.data()[1], 3.0f, EPSILON);
	EXPECT_NEAR(q.data()[2], 4.0f, EPSILON);
}

TEST(QuatRotation, IdentityRotation)
{
	Quat q(0.0f, true, { 1.0f, 0.0f, 0.0f });
	EXPECT_NEAR(q.data()[3], 1.0f, EPSILON);
	EXPECT_NEAR(q.data()[0], 0.0f, EPSILON);
}

TEST(QuatRotation, AxisAlignment)
{
	Quat q(90.0f, false, { 0.0f, 1.0f, 0.0f });
	vector3_t vec{ 1.0f, 0.0f, 0.0f };
	auto res = q * vec;
	EXPECT_NEAR(res.x, 0.0f, EPSILON);
	EXPECT_NEAR(res.z, -1.0f, EPSILON);
}

TEST(QuatOperations, Addition)
{
	Quat q1(1.0f, 2.0f, 3.0f, 4.0f);
	Quat q2(5.0f, 6.0f, 7.0f, 8.0f);
	Quat res = q1 + q2;
	EXPECT_NEAR(res.data()[3], 6.0f, EPSILON);
	EXPECT_NEAR(res.data()[0], 8.0f, EPSILON);
}

TEST(QuatOperations, ScalarMultiplication)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	Quat res = 2.0f * q;
	EXPECT_NEAR(res.data()[3], 2.0f, EPSILON);
	EXPECT_NEAR(res.data()[0], 4.0f, EPSILON);
}

TEST(QuatOperations, Conjugate)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	Quat cq = ~q;
	EXPECT_NEAR(cq.data()[3], 1.0f, EPSILON);
	EXPECT_NEAR(cq.data()[0], -2.0f, EPSILON);
}

TEST(QuatProperties, Norm)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	float n = static_cast< float >(q);
	EXPECT_NEAR(n, sqrt(30.0f), EPSILON);
}

TEST(QuatProperties, IdentityMultiplication)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	Quat identity(1.0f, 0.0f, 0.0f, 0.0f);
	Quat res = q * identity;
	EXPECT_NEAR(res.data()[3], q.data()[3], EPSILON);
	EXPECT_NEAR(res.data()[0], q.data()[0], EPSILON);
}

TEST(QuatMatrix, RotationMatrixIdentity)
{
	Quat q(1.0f, 0.0f, 0.0f, 0.0f);
	auto mat = q.rotation_matrix();
	for (int i = 0; i < 9; i += 4)
		EXPECT_NEAR(mat.m[i], 1.0f, EPSILON);
}

TEST(QuatMatrix, MatrixMultiplication)
{
	Quat q(90.0f, false, { 0.0f, 1.0f, 0.0f });
	auto mat = q.rotation_matrix();
	vector3_t vec{ 1.0f, 0.0f, 0.0f };

	float x = mat.m[0] * vec.x + mat.m[1] * vec.y + mat.m[2] * vec.z;
	float z = mat.m[6] * vec.x + mat.m[7] * vec.y + mat.m[8] * vec.z;

	EXPECT_NEAR(x, 0.0f, EPSILON);
	EXPECT_NEAR(z, -1.0f, EPSILON);
}

TEST(QuatVector, DoubleRotation)
{
	Quat q1(90.0f, false, { 0.0f, 1.0f, 0.0f });
	Quat q2(90.0f, false, { 1.0f, 0.0f, 0.0f });
	vector3_t vec{ 1.0f, 0.0f, 0.0f };
	auto res = q2 * (q1 * vec);
	EXPECT_NEAR(res.y, 1.0f, EPSILON);
}

TEST(QuatEdgeCases, ZeroQuaternion)
{
	Quat q(0.0f, 0.0f, 0.0f, 0.0f);
	EXPECT_NEAR(static_cast< float >(q), 0.0f, EPSILON);
}

TEST(QuatEdgeCases, Normalization)
{
	Quat q(0.0f, 1.0f, 2.0f, 3.0f);
	Quat nq = q.normalized();

	EXPECT_NEAR(nq.norm(), 1.0f, EPSILON);

	const float* data = nq.data();
	float expected_w = 0.0f / sqrtf(14.0f);
	float expected_x = 1.0f / sqrtf(14.0f);
	float expected_y = 2.0f / sqrtf(14.0f);
	float expected_z = 3.0f / sqrtf(14.0f);

	EXPECT_NEAR(data[3], expected_w, EPSILON);
	EXPECT_NEAR(data[0], expected_x, EPSILON);
	EXPECT_NEAR(data[1], expected_y, EPSILON);
	EXPECT_NEAR(data[2], expected_z, EPSILON);
}

TEST(QuatOperations, MultiplicationOrder)
{
	Quat qx(90.0f, false, { 1.0f, 0.0f, 0.0f });
	Quat qy(90.0f, false, { 0.0f, 1.0f, 0.0f });
	Quat qxy = qx * qy;
	Quat qyx = qy * qx;
	EXPECT_FALSE(qxy == qyx);
}

TEST(QuatProperties, ConjugateInversion)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	Quat cq = ~q;
	Quat product = q * cq;

	float expected =
		q.data()[0] * q.data()[0] + q.data()[1] * q.data()[1] + q.data()[2] * q.data()[2] + q.data()[3] * q.data()[3];

	EXPECT_NEAR(product.data()[3], expected, EPSILON);
}

TEST(QuatVector, ChainedOperations)
{
	Quat q1(45.0f, false, { 1.0f, 0.0f, 0.0f });
	Quat q2(45.0f, false, { 0.0f, 1.0f, 0.0f });
	vector3_t vec{ 0.0f, 0.0f, 1.0f };
	auto res = (q2 * q1) * vec;

	EXPECT_NEAR(res.x, 0.5f, 0.01f);
	EXPECT_NEAR(res.y, -0.707f, 0.01f);
	EXPECT_NEAR(res.z, 0.5f, 0.01f);
}

TEST(QuatMatrix, ConversionConsistency)
{
	Quat q(30.0f, false, { 1.0f, 1.0f, 0.0f });
	auto mat = q.rotation_matrix();
	Quat from_mat(mat);
	EXPECT_NEAR(q.data()[3], from_mat.data()[3], 0.1f);
}

TEST(QuatOperations, Division)
{
	Quat q(1.0f, 2.0f, 3.0f, 4.0f);
	Quat q_inv = q.inverse();
	Quat res = q * q_inv;

	EXPECT_NEAR(res.data()[3], 1.0f, EPSILON);
	EXPECT_NEAR(res.data()[0], 0.0f, EPSILON);
	EXPECT_NEAR(res.data()[1], 0.0f, EPSILON);
	EXPECT_NEAR(res.data()[2], 0.0f, EPSILON);
}

TEST(QuatRotation, Rotation180Degrees)
{
	Quat q(180.0f, false, { 1.0f, 0.0f, 0.0f });
	vector3_t vec{ 0.0f, 1.0f, 0.0f };
	auto res = q * vec;
	EXPECT_NEAR(res.x, 0.0f, EPSILON);
	EXPECT_NEAR(res.y, -1.0f, EPSILON);
}

TEST(QuatRotation, Rotation360Degrees)
{
	Quat q(360.0f, false, { 0.0f, 1.0f, 0.0f });
	vector3_t vec{ 1.0f, 0.0f, 0.0f };
	auto res = q * vec;
	EXPECT_NEAR(res.x, 1.0f, EPSILON);
	EXPECT_NEAR(res.z, 0.0f, EPSILON);
}

TEST(QuatRotation, CombinedRotations)
{
	Quat qx(90.0f, false, { 1.0f, 0.0f, 0.0f });

	Quat qy(90.0f, false, { 0.0f, 1.0f, 0.0f });

	vector3_t vec{ 0.0f, 0.0f, 1.0f };

	auto res = (qx * qy) * vec;

	EXPECT_NEAR(res.x, 1.0f, EPSILON);
	EXPECT_NEAR(res.y, 0.0f, EPSILON);
	EXPECT_NEAR(res.z, 0.0f, EPSILON);
}

TEST(QuatMatrix, FromToMatrixConsistency)
{
	Quat q(45.0f, false, { 1.0f, 1.0f, 0.0f });
	Matrix3x3 mat = q.rotation_matrix();
	Quat from_mat(mat);
	EXPECT_NEAR(fabs(q.data()[3]), fabs(from_mat.data()[3]), 0.1f);
	EXPECT_NEAR(fabs(q.data()[0]), fabs(from_mat.data()[0]), 0.1f);
}

TEST(QuatEdgeCases, ZeroAxis)
{
	Quat q(90.0f, false, { 0.0f, 0.0f, 0.0f });
	EXPECT_NEAR(q.data()[3], 1.0f, EPSILON);
}

TEST(QuatEdgeCases, ZeroAngle)
{
	Quat q(0.0f, false, { 1.0f, 0.0f, 0.0f });
	EXPECT_NEAR(q.data()[3], 1.0f, EPSILON);
}

TEST(QuatUnits, RadiansVsDegrees)
{
	Quat q_deg(90.0f, false, { 0.0f, 1.0f, 0.0f });
	Quat q_rad(M_PI / 2, true, { 0.0f, 1.0f, 0.0f });
	EXPECT_NEAR(q_deg.data()[3], q_rad.data()[3], EPSILON);
	EXPECT_NEAR(q_deg.data()[0], q_rad.data()[0], EPSILON);
}

TEST(QuatNormalization, NormalizedQuat)
{
	Quat q(0.0f, 2.0f, 3.0f, 4.0f);
	Quat nq = q.normalized();
	EXPECT_NEAR(nq.norm(), 1.0f, EPSILON);
	EXPECT_NEAR(nq.data()[0], 2.0f / 5.38516f, EPSILON);
}

TEST(QuatComparison, NearEquality)
{
	Quat q1(1.0f, 2.0f, 3.0f, 4.0f);
	Quat q2(1.00001f, 2.00001f, 3.00001f, 4.00001f);
	EXPECT_NEAR(q1.data()[3], q2.data()[3], 0.001f);
	EXPECT_NEAR(q1.data()[0], q2.data()[0], 0.001f);
	EXPECT_NEAR(q1.data()[1], q2.data()[1], 0.001f);
	EXPECT_NEAR(q1.data()[2], q2.data()[2], 0.001f);
}

TEST(QuatEdgeCases, IdentityRotationMatrix)
{
	Quat q;
	Matrix3x3 mat = q.rotation_matrix();
	for (int i = 0; i < 9; i += 4)
	{
		EXPECT_NEAR(mat.m[i], 1.0f, EPSILON);
	}
}

TEST(QuatOperations, InverseIdentity)
{
	Quat q(1.0f, 0.0f, 0.0f, 0.0f);
	Quat inv = q.inverse();
	EXPECT_NEAR(inv.data()[3], 1.0f, EPSILON);
}

int main(int argc, char** argv)
{
	testing::InitGoogleTest(&argc, argv);
	return RUN_ALL_TESTS();
}
