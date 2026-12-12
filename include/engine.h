#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <variant>
#include <vector>

// Physics uses meters, seconds, kilograms, radians, and positive Y up.
struct Vect2 {
    float x = 0, y = 0;
    constexpr Vect2() = default;
    constexpr Vect2(float x, float y) : x(x), y(y) {}
    Vect2 add(Vect2 other) const;
    Vect2 sub(Vect2 other) const;
    Vect2 scale(float scalar) const;
    float dot(Vect2 other) const;
    float cross2d(Vect2 other) const;
    Vect2 crossSv(float scalar) const; // scalar cross vector
    float length_squared() const;
    float length() const;
    Vect2 normalized() const; // (1, 0) for a zero vector
    Vect2 rotate(float radians) const;
    Vect2 rotate90CW() const;
    Vect2 min(Vect2 other) const;
    Vect2 max(Vect2 other) const;
    Vect2 operator+(Vect2 other) const;
    Vect2 operator-(Vect2 other) const;
    Vect2 operator-() const;
    Vect2 operator*(float scalar) const;
    Vect2& operator+=(Vect2 other);
    Vect2& operator-=(Vect2 other);
};

struct AABB {
    Vect2 min, max;
    AABB();
    AABB(Vect2 min, Vect2 max);
    bool overlaps(const AABB& other) const;
    void expand(Vect2 point);
};
struct CircleShape {
    float radius;
    Vect2 offset;
    explicit CircleShape(float radius, Vect2 offset = {});
    bool contains_local_point(Vect2 point) const;
};
class ConvexPolygonShape {
public:
    explicit ConvexPolygonShape(std::vector<Vect2> ccwVertices);
    const std::vector<Vect2>& vertices() const;
    const std::vector<Vect2>& normals() const;
    bool contains_local_point(Vect2 point) const;
private:
    std::vector<Vect2> vertices_, normals_;
};
using Shape = std::variant<CircleShape, ConvexPolygonShape>;

class Body {
public:
    Vect2 pos, vel;
    float theta = 0, omega = 0;
    float friction = 0.6f, restitution = 0.05f;
    std::uint32_t collisionMask = 0xFFFFFF, collisionMaskIgnore = 0;
    Body(Vect2 position, std::vector<Shape> shapes, float mass,
         float momentOfInertia, bool isStatic = false);
    Body(const Body&) = delete;
    Body& operator=(const Body&) = delete;
    std::uint64_t id() const;
    bool is_static() const;
    float mass() const;
    float inertia() const;
    float inverse_mass() const;
    float inverse_inertia() const;
    const std::vector<Shape>& shapes() const;
    Vect2 local_to_world(Vect2 point) const;
    Vect2 world_to_local(Vect2 point) const;
    Vect2 velocity_at(Vect2 worldPoint) const;
    AABB get_aabb() const;
    bool contains_point(Vect2 worldPoint) const;
    void apply_impulse(Vect2 impulse, Vect2 worldPoint);
    void apply_angular_impulse(float impulse);
    // Forces last for one fixed step. Use World::before_step for sustained forces.
    void apply_force(Vect2 force, Vect2 worldPoint);
    void apply_torque(float torque);
    void integrate_velocity(Vect2 gravity, float dt);
    void integrate_position(float dt);
    void clear_forces();
private:
    friend class World;
    std::uint64_t id_ = 0;
    std::vector<Shape> shapes_;
    bool static_;
    float mass_, inertia_, inverseMass_, inverseInertia_;
    Vect2 force_;
    float torque_ = 0;
};

enum class Stabilization { Off, Baumgarte, Soft };
struct SoftSettings { float hertz = 30, dampingRatio = 10; };
struct SolverSettings {
    Stabilization mode = Stabilization::Soft;
    int iterations = 10;
    bool warmStarting = true;
    float linearSlop = 0.002f, baumgarteFactor = 0.1f;
    SoftSettings contactSoft;
    SoftSettings jointSoft{60, 0};
    float contactSpeed = 3, restitutionThreshold = 1;
};

enum class FeatureType : std::uint8_t { Circle, Vertex, Edge };
struct ContactFeature {
    FeatureType typeA = FeatureType::Circle;
    std::uint32_t indexA = 0;
    FeatureType typeB = FeatureType::Circle;
    std::uint32_t indexB = 0;
    bool operator==(const ContactFeature&) const = default;
};
struct ContactKey {
    std::uint64_t bodyA = 0, bodyB = 0;
    std::size_t shapeA = 0, shapeB = 0;
    ContactFeature feature;
    bool operator==(const ContactKey&) const = default;
};
struct ManifoldPoint {
    Vect2 point;
    float penetration = 0;
    ContactFeature feature;
};
struct CollisionManifold {
    Body* bodyA = nullptr;
    Body* bodyB = nullptr;
    std::size_t shapeA = 0, shapeB = 0;
    Vect2 normal; // A -> B, including for offset compound shapes
    std::vector<ManifoldPoint> points;
};
class CollisionHelper {
public:
    static bool should_collide(const Body& a, const Body& b);
    static std::vector<CollisionManifold> check_collision(Body& a, Body& b);
    static std::vector<CollisionManifold> handle_collisions(
        const std::vector<std::unique_ptr<Body>>& bodies);
};

class Constraint {
public:
    Body& bodyA;
    Body& bodyB;
    std::optional<SolverSettings> settings;
    Constraint(Body& a, Body& b);
    virtual ~Constraint() = default;
    virtual void prepare(float dt, const SolverSettings& defaults) = 0;
    virtual void warm_start() = 0;
    virtual void solve(float dt) = 0;
protected:
    SolverSettings activeSettings_;
};
class ContactConstraint final : public Constraint {
public:
    ContactKey key;
    Vect2 worldPoint, normal;
    float penetration;
    bool reused = false;
    float normalImpulse = 0, tangentImpulse = 0;
    ContactConstraint(Body& a, Body& b, ContactKey key, Vect2 point,
                      Vect2 normal, float penetration);
    void prepare(float dt, const SolverSettings& defaults) override;
    void warm_start() override;
    void solve(float dt) override;
    void apply_restitution();
private:
    Vect2 tangent_;
    float normalMass_ = 0, tangentMass_ = 0;
    float friction_ = 0, restitution_ = 0, impactVelocity_ = 0;
    float bias_ = 0, massScale_ = 1, impulseScale_ = 0;
    void apply(Vect2 impulse);
};
class RevoluteConstraint final : public Constraint {
public:
    const Vect2 localA, localB;
    std::optional<float> lowerAngleLimit, upperAngleLimit;
    bool motorEnabled = false;
    float motorSpeed = 0, maxMotorTorque = 5;
    std::optional<float> motorTargetAngle;
    float motorHertz = 6, motorDampingRatio = 1;
    RevoluteConstraint(Body& a, Body& b, Vect2 worldPoint,
                       std::optional<float> lower = {}, std::optional<float> upper = {});
    void prepare(float dt, const SolverSettings& defaults) override;
    void warm_start() override;
    void solve(float dt) override;
    void set_motor_speed(float radiansPerSecond, float maxTorque);
    void set_motor_target_angle(float radians, float maxTorque = 5,
                                float hertz = 6, float dampingRatio = 1,
                                bool wrapToClosest = true);
    void disable_motor();
    float get_rotation() const;
    float motor_impulse() const;
private:
    Vect2 worldA_, worldB_, rA_, rB_, pointImpulse_, pointBias_;
    float k11_ = 0, k12_ = 0, k22_ = 0;
    float massScale_ = 1, impulseScale_ = 0;
    float motorImpulse_ = 0, lowerImpulse_ = 0, upperImpulse_ = 0;
    float motorGamma_ = 0, motorBias_ = 0, limitBiasRate_ = 0, previousDt_ = 0;
    void apply_point(Vect2 impulse);
    void apply_angle(float impulse);
    void solve_point();
    void solve_motor(float dt);
    void solve_limits(float dt);
};

class World {
public:
    Vect2 gravity{0, -9.81f};
    SolverSettings settings;
    // Called once per fixed step, before force integration. Do not remove bodies here.
    std::function<void(World&, float)> before_step;
    World() = default;
    explicit World(Vect2 gravity);
    Body& add_body(Vect2 position, std::vector<Shape> shapes, float mass,
                   float inertia, bool isStatic = false);
    Body& add_box(float x, float y, float width, float height,
                  float density = 1, bool isStatic = false);
    Body& add_circle(float x, float y, float radius, float density = 1, bool isStatic = false);
    // length is the distance between circle centers; position is the combined COM.
    Body& add_capsule(float x, float y, float length, float r1, float r2,
                      float density = 1, bool isStatic = false);
    RevoluteConstraint& add_revolute_constraint(Body& a, Body& b, Vect2 anchor,
                                               std::optional<float> lower = {},
                                               std::optional<float> upper = {});
    bool remove_body(std::uint64_t id);
    void clear();
    const std::vector<std::unique_ptr<Body>>& bodies() const;
    const std::vector<std::unique_ptr<RevoluteConstraint>>& joints() const;
    const std::vector<ContactConstraint>& contacts() const;
    int step(double elapsed, double fixedDt = 1.0 / 240.0, int maxSteps = 10);
    void step_fixed(float dt);
    void update_state(float elapsed);
    void detect_collisions();
    void solve_constraints(float dt);
private:
    std::uint64_t nextId_ = 1;
    std::vector<std::unique_ptr<Body>> bodies_;
    std::vector<std::unique_ptr<RevoluteConstraint>> joints_;
    std::vector<ContactConstraint> contacts_;
    double accumulator_ = 0;
    float previousDt_ = 0;
};
