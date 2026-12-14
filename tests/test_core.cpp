#include <algorithm>
#include <atomic>
#include <numeric>
#include <vector>

#include "fd/core/job_system.hpp"
#include "fd/core/math.hpp"
#include "fd/core/status.hpp"
#include "fd_test.hpp"
#include "test_util.hpp"

using namespace fd;

TEST_CASE("core/vec3 basics and handedness") {
  CHECK(cross(Vec3::unit_x(), Vec3::unit_y()) == Vec3::unit_z());
  CHECK_NEAR(length(Vec3{3, 4, 0}), 5.0f, 1e-6f);
  CHECK_VEC_NEAR(normalize(Vec3{0, 0, 0}, Vec3::unit_x()), Vec3::unit_x(), 0);
  CHECK_VEC_NEAR(normalize(Vec3{0, 0, 2}), Vec3::unit_z(), 1e-6f);
  CHECK_VEC_NEAR(reject(Vec3{1, 2, 3}, Vec3::unit_y()), (Vec3{1, 0, 3}), 1e-6f);
  CHECK_NEAR(signed_angle(Vec3::unit_x(), Vec3::unit_z(), Vec3::unit_y()), -kHalfPi, 1e-5f);
  CHECK_NEAR(wrap_angle(3.0f * kPi), kPi, 1e-5f);
  CHECK_NEAR(wrap_angle(-0.5f), -0.5f, 1e-6f);
  fdtest::Rng rng(1);
  for (int i = 0; i < 200; ++i) {
    const Vec3 v = rng.unit_vector();
    CHECK_NEAR(dot(v, any_orthogonal(v)), 0.0f, 1e-5f);
    CHECK_NEAR(length(any_orthogonal(v)), 1.0f, 1e-5f);
  }
}

TEST_CASE("core/quat rotation and composition order") {
  const Quat qz = from_axis_angle(Vec3::unit_z(), kHalfPi);
  const Quat qx = from_axis_angle(Vec3::unit_x(), kHalfPi);
  CHECK_VEC_NEAR(rotate(qz, Vec3::unit_x()), Vec3::unit_y(), 1e-6f);
  // (qx * qz) applies qz first: X -> Y -> Z.
  CHECK_VEC_NEAR(rotate(qx * qz, Vec3::unit_x()), Vec3::unit_z(), 1e-6f);
  CHECK_QUAT_NEAR(qz * conjugate(qz), Quat::identity(), 1e-6f);
  CHECK_NEAR(angle(qz), kHalfPi, 1e-5f);
  CHECK_NEAR(angle(negate(qz)), kHalfPi, 1e-5f);
  Vec3 ax;
  float an;
  to_axis_angle(qz, ax, an);
  CHECK_VEC_NEAR(ax, Vec3::unit_z(), 1e-6f);
  CHECK_NEAR(an, kHalfPi, 1e-6f);
}

TEST_CASE("core/quat from_to handles random, equal and opposite vectors") {
  fdtest::Rng rng(2);
  for (int i = 0; i < 500; ++i) {
    const Vec3 a = rng.unit_vector(), b = rng.unit_vector();
    CHECK_VEC_NEAR(rotate(from_to(a, b), a), b, 2e-5f);
    CHECK_VEC_NEAR(rotate(from_to(a, -a), a), -a, 2e-5f);
    CHECK_QUAT_NEAR(from_to(a, a), Quat::identity(), 1e-6f);
  }
  CHECK_VEC_NEAR(rotate(from_to(Vec3::unit_x(), -Vec3::unit_x()), Vec3::unit_x()), -Vec3::unit_x(), 1e-6f);
}

TEST_CASE("core/quat interpolation") {
  fdtest::Rng rng(3);
  for (int i = 0; i < 200; ++i) {
    const Quat a = rng.rotation(), b = rng.rotation();
    CHECK_QUAT_NEAR(slerp(a, b, 0.0f), a, 1e-5f);
    CHECK_QUAT_NEAR(slerp(a, b, 1.0f), b, 1e-5f);
    CHECK_QUAT_NEAR(nlerp(a, b, 1.0f), b, 1e-5f);
    // slerp halfway lies at half the shortest-arc angle from both ends.
    const Quat m = slerp(a, b, 0.5f);
    const float full = angle(conjugate(a) * b);
    CHECK_NEAR(angle(conjugate(a) * m), 0.5f * full, 2e-3f);
    CHECK_NEAR(angle(conjugate(m) * b), 0.5f * full, 2e-3f);
    // Shortest path even when one input is negated.
    CHECK_QUAT_NEAR(slerp(a, negate(b), 0.5f), m, 1e-4f);
    CHECK_QUAT_NEAR(nlerp(a, negate(b), 0.3f), nlerp(a, b, 0.3f), 1e-5f);
  }
}

TEST_CASE("core/quat swing twist, scaled axis, pow, look rotation, basis") {
  fdtest::Rng rng(4);
  for (int i = 0; i < 300; ++i) {
    const Quat q = rng.rotation();
    const Vec3 axis = rng.unit_vector();
    Quat swing, twist;
    swing_twist(q, axis, swing, twist);
    CHECK_QUAT_NEAR(swing * twist, q, 1e-5f);
    // Twist rotates about the axis only; swing moves the axis without spinning around it.
    CHECK_VEC_NEAR(rotate(twist, axis), axis, 1e-4f);
    const Vec3 sa = rotate(swing, axis);
    CHECK_VEC_NEAR(rotate(from_to(axis, sa), axis), sa, 1e-4f);

    CHECK_QUAT_NEAR(from_scaled_axis(to_scaled_axis(q)), q, 1e-5f);
    CHECK_QUAT_NEAR(pow(q, 0.5f) * pow(q, 0.5f), q, 1e-4f);

    const Vec3 fwd = rng.unit_vector();
    const Quat look = look_rotation(fwd, Vec3::unit_y());
    CHECK_VEC_NEAR(rotate(look, Vec3::unit_z()), fwd, 1e-4f);
    CHECK_NEAR(dot(rotate(look, Vec3::unit_x()), Vec3::unit_y()), 0.0f, 1e-4f);

    const Quat rebuilt = from_basis(rotate(q, Vec3::unit_x()), rotate(q, Vec3::unit_y()), rotate(q, Vec3::unit_z()));
    CHECK_QUAT_NEAR(rebuilt, q, 1e-5f);
  }
  // Degenerate: look straight up must not produce NaN.
  CHECK(is_finite(look_rotation(Vec3::unit_y(), Vec3::unit_y())));
}

TEST_CASE("core/transform composition, inverse and to_local") {
  fdtest::Rng rng(5);
  for (int i = 0; i < 300; ++i) {
    const float s1 = rng.uniform(0.5f, 2.0f), s2 = rng.uniform(0.5f, 2.0f);
    const Transform a{rng.rotation(), rng.vec(-3, 3), Vec3(s1)};
    const Transform b{rng.rotation(), rng.vec(-3, 3), Vec3(s2)};
    const Transform c{rng.rotation(), rng.vec(-3, 3), rng.vec(0.5f, 2.0f)};
    const Vec3 p = rng.vec(-2, 2);
    CHECK(near_equal((a * b) * c, a * (b * c), 1e-4f));
    CHECK_VEC_NEAR(transform_point(a * b, p), transform_point(a, transform_point(b, p)), 1e-4f);
    CHECK(near_equal(inverse(a) * a, Transform::identity(), 1e-5f));
    CHECK_VEC_NEAR(inverse_transform_point(a, transform_point(a, p)), p, 1e-4f);
    // Non-uniform scale: to_local must reconstruct exactly.
    const Transform world{rng.rotation(), rng.vec(-3, 3), rng.vec(0.5f, 2.0f)};
    CHECK(near_equal(c * to_local(c, world), world, 1e-4f));
    CHECK(near_equal(c * inverse(c), Transform::identity(), 1e-4f));
    // Matrix round trip.
    const Transform back = to_transform(to_matrix(c));
    CHECK(near_equal(back, c, 1e-4f));
    CHECK_VEC_NEAR(transform_point(to_matrix(c), p), transform_point(c, p), 1e-4f);
    CHECK_VEC_NEAR(transform_point(to_matrix(a) * to_matrix(b), p), transform_point(a * b, p), 1e-4f);
  }
}

TEST_CASE("core/status and result") {
  const Status ok;
  CHECK(ok.is_ok());
  const Status bad(Errc::not_found, "bone 'x'");
  CHECK(!bad);
  CHECK(bad.to_string() == "not_found: bone 'x'");
  Result<int> r = 7;
  CHECK(r.has_value());
  CHECK(*r == 7);
  Result<int> e(Errc::invalid_argument, "nope");
  CHECK(!e.has_value());
  CHECK(e.status().code() == Errc::invalid_argument);
}

TEST_CASE("core/job system covers every index once and is deterministic") {
  for (unsigned workers : {0u, 1u, 3u, 7u}) {
    JobSystem jobs(workers);
    std::vector<int> hits(10007, 0);
    jobs.parallel_for(hits.size(), 64, [&](std::size_t b, std::size_t e) {
      for (std::size_t i = b; i < e; ++i) hits[i] += 1;
    });
    CHECK(std::all_of(hits.begin(), hits.end(), [](int h) { return h == 1; }));

    std::vector<float> out(5000);
    jobs.parallel_for(out.size(), 7, [&](std::size_t b, std::size_t e) {
      for (std::size_t i = b; i < e; ++i) out[i] = std::sin(static_cast<float>(i) * 0.37f) * 3.0f;
    });
    bool same = true;
    for (std::size_t i = 0; i < out.size(); ++i) same = same && out[i] == std::sin(static_cast<float>(i) * 0.37f) * 3.0f;
    CHECK(same);

    std::atomic<int> calls{0};
    jobs.parallel_for(0, 4, [&](std::size_t, std::size_t) { ++calls; });
    CHECK(calls.load() == 0);
    jobs.parallel_for(3, 100, [&](std::size_t b, std::size_t e) { calls += static_cast<int>(e - b); });
    CHECK(calls.load() == 3);
    // Repeated use of the same pool.
    for (int rep = 0; rep < 50; ++rep) {
      std::atomic<int> sum{0};
      jobs.parallel_for(100, 3, [&](std::size_t b, std::size_t e) { sum += static_cast<int>(e - b); });
      CHECK(sum.load() == 100);
    }
  }
}
