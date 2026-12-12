#include "engine.h"

#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <string>

namespace {
constexpr float dt = 1.0f / 240;
constexpr float pi = std::numbers::pi_v<float>;
void check(bool value, const std::string& message) { if (!value) throw std::runtime_error(message); }
void near(float a, float b, float tolerance, const std::string& message) {
    check(std::isfinite(a) && std::abs(a - b) <= tolerance,
          message + ": got " + std::to_string(a) + ", expected " + std::to_string(b));
}
void near(Vect2 a, Vect2 b, float tolerance, const std::string& message) {
    near(a.x, b.x, tolerance, message + " x"); near(a.y, b.y, tolerance, message + " y");
}
void rejects(const std::function<void()>& fn) {
    bool threw = false;
    try { fn(); } catch (const std::invalid_argument&) { threw = true; }
    check(threw, "Expected invalid_argument");
}
void simulate(World& w, int steps) { for (int i = 0; i < steps; ++i) w.step_fixed(dt); }
Body& floor(World& w) { return w.add_box(0, -0.5f, 100, 1, 1, true); }
void math_and_shapes() {
    near(Vect2{1, 0}.rotate(pi / 2), {0, 1}, 1e-6f, "Rotation");
    near(Vect2{}.normalized(), {1, 0}, 0, "Zero normalization");
    near(Vect2{2, 3}.crossSv(4), {-12, 8}, 0, "Scalar cross vector");
    near(Vect2{2, 3}.cross2d({-4, 5}), 22, 0, "Vector cross vector");
    AABB box; box.expand({-2, -1}); box.expand({3, 4});
    check(box.overlaps({{3, 0}, {5, 1}}), "AABB touching");
    check(!box.overlaps({{4, 5}, {6, 7}}), "AABB separated");
    ConvexPolygonShape p({{-1,-1}, {1,-1}, {1,1}, {-1,1}});
    check(p.contains_local_point({1, 0}), "Boundary containment");
    check(!p.contains_local_point({1.01f, 0}), "Outside point");
    rejects([] { ConvexPolygonShape p({{0,0}, {0,1}, {1,0}}); });
    rejects([] { ConvexPolygonShape p({{0,0}, {1,0}, {.1f,.1f}, {0,1}}); });
    rejects([] { CircleShape c(0); });
}
void body_dynamics() {
    Body b({2, 3}, {CircleShape{1}}, 2, 4);
    b.apply_impulse({4, 0}, b.pos + Vect2{0, 2});
    near(b.vel, {2, 0}, 0, "Impulse velocity"); near(b.omega, -2, 0, "Off-center impulse spin");
    b.apply_force({0, 8}, b.pos + Vect2{1, 0}); b.apply_torque(4);
    b.integrate_velocity({0, 0}, .5f);
    near(b.vel, {2, 2}, 0, "Force integration"); near(b.omega, -.5f, 0, "Torque integration");
    b.clear_forces(); b.integrate_velocity({}, .5f); near(b.omega, -.5f, 0, "Forces clear");
    b.theta = .73f;
    near(b.world_to_local(b.local_to_world({.2f, -3})), {.2f, -3}, 1e-6f, "Transform roundtrip");
    Body fixed({2, 4}, {CircleShape{1}}, 0, 0, true);
    fixed.apply_impulse({100, 300}, {}); fixed.apply_torque(100); fixed.integrate_velocity({0, -10}, 1);
    fixed.integrate_position(1); near(fixed.pos, {2,4}, 0, "Static position");
    near(fixed.vel, {}, 0, "Static velocity"); near(fixed.omega, 0, 0, "Static spin");
}
void factories_and_capsules() {
    World w;
    auto& box = w.add_box(0, 0, 2, 3, 4);
    near(box.mass(), 24, 1e-5f, "Box mass"); near(box.inertia(), 26, 1e-5f, "Box inertia");
    auto& c = w.add_circle(0, 0, 2, 3);
    near(c.mass(), 12*pi, 1e-5f, "Circle mass"); near(c.inertia(), 24*pi, 1e-5f, "Circle inertia");
    auto& capsule = w.add_capsule(0, 0, 2, 1, 1);
    const float expectedI = 4 * (4 + 4) / 12.0f + pi / 2 + pi + 8.0f / 3;
    near(capsule.mass(), 4 + pi, 1e-5f, "Capsule area"); near(capsule.inertia(), expectedI, 1e-5f, "Capsule inertia");
    auto& asymmetric = w.add_capsule(0, 0, 2, .3f, .7f, 2);
    auto& scaled = w.add_capsule(0, 0, 4, .6f, 1.4f, 2);
    near(scaled.mass(), 4*asymmetric.mass(), 1e-4f, "Area scales quadratically");
    near(scaled.inertia(), 16*asymmetric.inertia(), 1e-4f, "2D inertia scales quartically");
    // Independent numerical integration of the union of collision shapes.
    const auto bounds = asymmetric.get_aabb();
    constexpr int slices = 20000;
    const double dx = (bounds.max.x - bounds.min.x) / slices;
    double area = 0, first = 0, polar = 0;
    for (int i = 0; i < slices; ++i) {
        const double x = bounds.min.x + (i + .5) * dx;
        double h = 0;
        for (const auto& shape : asymmetric.shapes()) {
            if (const auto* circle = std::get_if<CircleShape>(&shape)) {
                const double rx = x - circle->offset.x;
                if (std::abs(rx) <= circle->radius) h = std::max(h, std::sqrt(circle->radius*circle->radius - rx*rx));
            } else {
                const auto& v = std::get<ConvexPolygonShape>(shape).vertices();
                for (std::size_t j = 0; j < v.size(); ++j) {
                    const auto a = v[j], b = v[(j+1)%v.size()];
                    if (a.x == b.x || x < std::min(a.x,b.x) || x > std::max(a.x,b.x)) continue;
                    h = std::max(h, a.y + (b.y-a.y) * (x-a.x)/(b.x-a.x));
                }
            }
        }
        area += 2*h*dx; first += 2*x*h*dx; polar += (2*x*x*h + 2*h*h*h/3)*dx;
    }
    near(asymmetric.mass(), float(2*area), 1e-4f, "Asymmetric hull mass");
    near(float(first/area), 0, 1e-5f, "Asymmetric centroid");
    near(asymmetric.inertia(), float(2*polar), 1e-4f, "Asymmetric hull inertia");
    near(w.add_capsule(0,0,0,1,1).inertia(), pi/2, 1e-5f, "Zero length capsule");
    near(w.add_capsule(0,0,.2f,.2f,1).mass(), pi, 1e-5f, "Contained endpoint capsule");
    rejects([&] { w.add_capsule(0,0,-1,1,1); });
}
void circle_collisions() {
    World w;
    auto& a = w.add_circle(0,0,1); auto& b = w.add_circle(1.5f,0,1);
    auto m = CollisionHelper::check_collision(a,b);
    check(m.size()==1 && m[0].points.size()==1, "Circle manifold");
    near(m[0].normal, {1,0}, 1e-6f, "Circle normal"); near(m[0].points[0].penetration, .5f, 1e-6f, "Circle depth");
    b.pos={0,0}; m=CollisionHelper::check_collision(a,b);
    near(m[0].normal.length(), 1, 1e-6f, "Coincident centers");
    b.pos={3,0}; check(CollisionHelper::check_collision(a,b).empty(), "Separated circles");
}
void polygon_collisions() {
    World w;
    auto& a = w.add_box(0,0,2,2); auto& b = w.add_box(1.5f,0,2,2);
    auto m=CollisionHelper::check_collision(a,b);
    check(m.size()==1 && m[0].points.size()==2, "Face contacts");
    near(m[0].normal, {1,0}, 1e-6f, "Face normal");
    for (auto p:m[0].points) near(p.penetration,.5f,1e-6f,"Face depth");
    b.pos={2,2}; m=CollisionHelper::check_collision(a,b);
    check(m.size()==1 && m[0].points.size()==1, "One-point clipping");
    near(m[0].points[0].point, {1,1}, 1e-6f, "Corner contact");
    b.pos={1.2f,.3f}; b.theta=.4f; m=CollisionHelper::check_collision(a,b);
    check(!m.empty(), "Rotated polygons overlap");
    b.pos={4,4}; check(CollisionHelper::check_collision(a,b).empty(), "Separated polygons");
    auto& inner=w.add_box(0,0,.5f,.5f);
    m=CollisionHelper::check_collision(a,inner);
    check(!m.empty() && m[0].points[0].penetration>1, "Contained polygon exit depth");
}
void circle_polygon_collisions() {
    World w;
    auto& p=w.add_box(0,0,2,2); auto& c=w.add_circle(1.3f,0,.5f);
    auto m=CollisionHelper::check_collision(c,p);
    near(m[0].normal, {-1,0}, 1e-6f, "Circle face normal");
    near(m[0].points[0].penetration,.2f,1e-6f,"Circle face depth");
    auto reverse=CollisionHelper::check_collision(p,c);
    near(reverse[0].normal,-m[0].normal,1e-6f,"Pair order normal");
    near(reverse[0].points[0].point,m[0].points[0].point,1e-6f,"Pair order point");
    c.pos={1.4f,1.4f}; check(CollisionHelper::check_collision(c,p).empty(), "Corner separating axis");
    c.pos={1.2f,1.2f}; m=CollisionHelper::check_collision(c,p);
    check(m[0].points[0].feature.typeB==FeatureType::Vertex,"Corner feature identity");
    c.pos={0,0}; m=CollisionHelper::check_collision(c,p);
    near(m[0].points[0].penetration,1.5f,1e-6f,"Contained circle exit depth");
}
void compounds_and_masks() {
    World w;
    auto& a=w.add_body({-5,0},{CircleShape{1,{5,0}}},1,1);
    auto& b=w.add_body({-10,0},{CircleShape{1,{11.5f,0}}},1,1);
    auto m=CollisionHelper::check_collision(a,b);
    near(m[0].normal,{1,0},1e-6f,"Normal follows shape centers, not COM");
    a.collisionMask=1; b.collisionMask=2; check(!CollisionHelper::should_collide(a,b),"Category mask");
    b.collisionMask=1; a.collisionMaskIgnore=1; check(!CollisionHelper::should_collide(a,b),"Ignore mask");
    a.collisionMaskIgnore=0; check(CollisionHelper::should_collide(a,b),"Enabled collision");
    check(!CollisionHelper::should_collide(a,a),"Self collision");
    std::vector<Shape> many;
    for(int i=0;i<20;++i) many.emplace_back(CircleShape{.4f,{float(i),0}});
    w.add_body({0,.4f},std::move(many),20,20); floor(w); w.detect_collisions();
    bool shape0=false, shape16=false;
    for(const auto& c:w.contacts()) { if(c.key.shapeA==0) shape0=true; if(c.key.shapeA==16) shape16=true; }
    check(shape0 && shape16,"Untruncated compound shape IDs");
}
void gravity_and_forces() {
    World w;
    auto& b=w.add_circle(0,100,.5f);
    simulate(w,240);
    near(b.vel.y,-9.81f,3e-5f,"Gravity velocity");
    near(b.pos.y,100 - 9.81f*dt*dt*240*241/2,2e-4f,"Semi-implicit integration");
    World driven({0,0}); auto& d=driven.add_circle(0,0,.5f);
    driven.before_step=[&](World&,float) { d.apply_force({d.mass()*2,0},d.pos); };
    simulate(driven,240); near(d.vel.x,2,1e-5f,"Sustained force at physics frequency");
}
void resting_contacts() {
    for(auto mode:{Stabilization::Baumgarte,Stabilization::Soft}) {
        World w; w.settings.mode=mode; floor(w);
        auto& c=w.add_circle(0,3,.5f); c.restitution=0;
        simulate(w,1200);
        near(c.pos.y,.5f,.015f,"Resting circle height"); near(c.vel.y,0,.02f,"Resting circle speed");
        check(!w.contacts().empty() && w.contacts()[0].reused,"Contact persistence");
        w.settings.warmStarting=false; simulate(w,240);
        near(c.pos.y,.5f,.02f,"Rest after disabling warm start");
        w.settings.warmStarting=true; simulate(w,240);
        near(c.pos.y,.5f,.02f,"Rest after enabling warm start");
    }
}
void stacks() {
    for(auto mode:{Stabilization::Baumgarte,Stabilization::Soft}) {
        World w; w.settings.mode=mode; floor(w);
        for(int i=0;i<5;++i) w.add_box(0,.51f+i*1.02f,1,1).restitution=0;
        simulate(w,2400);
        for(std::size_t i=1;i<w.bodies().size();++i) {
            const auto& b=*w.bodies()[i];
            near(b.pos.y,float(i)-.5f,.09f,"Stack height");
            near(b.pos.x,0,.1f,"Stack sideways drift"); near(b.vel.length(),0,.08f,"Stack resting speed");
        }
    }
}
void friction_and_bounce() {
    float speeds[2]{};
    for(int i=0;i<2;++i) {
        World w; floor(w).friction=float(i);
        auto& b=w.add_box(0,.5f,1,1); b.friction=float(i); b.restitution=0; b.vel={3,0};
        simulate(w,480); speeds[i]=std::abs(b.vel.x);
    }
    near(speeds[0],3,.01f,"Frictionless sliding"); check(speeds[1]<.05f,"Friction stops sliding");
    World w; w.settings.mode=Stabilization::Off; floor(w).restitution=1;
    auto& b=w.add_circle(0,.51f,.5f); b.restitution=.25f; b.vel.y=-5;
    float highest=0;
    for(int i=0;i<60;++i) { w.step_fixed(dt); highest=std::max(highest,b.vel.y); }
    near(highest,2.5f,.08f,"Restitution uses geometric mean");
    World slow; floor(slow).restitution=1;
    auto& s=slow.add_circle(0,.5f,.5f); s.restitution=1; s.vel.y=-.1f;
    slow.step_fixed(dt); check(s.vel.y<.02f,"Restitution threshold suppresses tiny bounce");
}
void warm_start_setting() {
    World w; auto& a=floor(w); auto& b=w.add_circle(0,.5f,.5f);
    ContactConstraint c(a,b,{}, {0,0},{0,1},0);
    c.normalImpulse=10; c.tangentImpulse=2;
    SolverSettings s; s.warmStarting=false; c.prepare(dt,s); c.warm_start();
    near(c.normalImpulse,0,0,"Warm-start normal reset"); near(c.tangentImpulse,0,0,"Warm-start tangent reset");
    near(b.vel,{},0,"Disabled warm start applies no impulse");
    s.warmStarting=true; c.normalImpulse=1; c.prepare(dt,s); c.warm_start();
    near(b.vel.y,b.inverse_mass(),1e-6f,"Enabled warm start applies impulse");
}
void joint_anchor_and_limits() {
    World w; auto& a=w.add_circle(0,3,.1f,1,true); a.collisionMask=0;
    auto& b=w.add_box(1,1,.4f,2);
    auto& j=w.add_revolute_constraint(a,b,a.pos);
    simulate(w,2400);
    near(b.local_to_world(j.localB),a.pos,.02f,"Pendulum anchor");
    World motor({0,0}); auto& base=motor.add_circle(0,0,.1f,1,true); base.collisionMask=0;
    auto& rotor=motor.add_circle(0,0,1);
    auto& limited=motor.add_revolute_constraint(base,rotor,{0,0},-.4f,.4f);
    limited.set_motor_speed(2,20); simulate(motor,720);
    near(limited.get_rotation(),.4f,.015f,"Upper angle limit");
    limited.set_motor_speed(-2,20); simulate(motor,720);
    near(limited.get_rotation(),-.4f,.015f,"Lower angle limit");
}
void motors() {
    for(int iterations:{1,10,30}) {
        World w({0,0}); w.settings.iterations=iterations;
        auto& a=w.add_circle(0,0,.1f,1,true); a.collisionMask=0;
        auto& b=w.add_circle(0,0,1); auto& j=w.add_revolute_constraint(a,b,{0,0});
        j.set_motor_speed(100,2); w.step_fixed(.01f);
        near(j.motor_impulse(),.02f,1e-6f,"Motor impulse cap");
        near(b.omega,.02f/b.inertia(),1e-6f,"Motor torque independent of iterations");
        w.step_fixed(.01f); near(b.omega,.04f/b.inertia(),1e-6f,"Motor torque with warm starting");
    }
    World w({0,0}); auto& a=w.add_circle(0,0,.1f,1,true); a.collisionMask=0;
    auto& b=w.add_circle(0,0,.5f); auto& j=w.add_revolute_constraint(a,b,{0,0});
    j.set_motor_target_angle(.7f,20,4,1); simulate(w,720);
    near(j.get_rotation(),.7f,.005f,"Servo target"); near(b.omega,0,.005f,"Servo damping");
    b.theta=6.2f; j.set_motor_target_angle(.1f);
    near(*j.motorTargetAngle,2*pi+.1f,1e-5f,"Nearest wrapped motor angle");
    j.lowerAngleLimit=0; j.upperAngleLimit=.5f; j.set_motor_target_angle(1,5,6,1,false);
    near(*j.motorTargetAngle,.5f,0,"Servo clamps target to limits");
    j.disable_motor(); check(!j.motorEnabled,"Disable motor");
}
std::vector<float> frame_schedule(int fps) {
    World w; floor(w);
    auto& c=w.add_circle(0,3,.5f); c.vel.x=.3f;
    w.add_box(2,4,1,1).theta=.3f;
    int steps=0;
    for(int i=0;i<fps*3;++i) steps+=w.step(1.0/fps);
    check(steps==720,"Frame schedule fixed-step count");
    std::vector<float> result;
    for(const auto& b:w.bodies()) {
        result.insert(result.end(),{b->pos.x,b->pos.y,b->vel.x,b->vel.y,b->theta,b->omega});
    }
    return result;
}
void timing_and_lifecycle() {
    auto reference=frame_schedule(30);
    for(int fps:{60,144}) {
        auto state=frame_schedule(fps);
        for(std::size_t i=0;i<state.size();++i) near(state[i],reference[i],1e-6f,"Frame-rate independence");
    }
    World w; check(w.step(100)==10,"Catch-up cap"); check(w.step(0)==0,"No leftover backlog");
    rejects([&] { w.step(-1); }); rejects([&] { w.step(1,0); }); rejects([&] { w.step_fixed(0); });
    auto& a=w.add_circle(0,0,1); auto* address=&a; const auto id=a.id();
    for(int i=0;i<300;++i) w.add_circle(float(i)+10,0,.1f);
    check(w.bodies()[0].get()==address,"Body references survive insertion");
    auto& b=w.add_circle(0,1,1); w.add_revolute_constraint(a,b,{0,.5f}); w.detect_collisions();
    check(w.remove_body(id),"Remove body"); check(w.joints().empty() && w.contacts().empty(),"Remove dependent references");
    w.clear(); check(w.bodies().empty(),"Clear world"); check(w.add_circle(0,0,1).id()>id,"IDs not reused after reset");
    World other; auto& external=other.add_circle(0,0,1);
    rejects([&] { w.add_revolute_constraint(*w.bodies()[0],external,{}); });
    w.settings.iterations=0; rejects([&] { w.step_fixed(dt); });
}
} // namespace

int main() {
    const std::pair<const char*,void(*)()> tests[]{
        {"math and shapes",math_and_shapes}, {"body dynamics",body_dynamics},
        {"factories and capsule moments",factories_and_capsules}, {"circle collisions",circle_collisions},
        {"polygon collisions",polygon_collisions}, {"circle-polygon collisions",circle_polygon_collisions},
        {"compounds and masks",compounds_and_masks}, {"gravity and forces",gravity_and_forces},
        {"resting contacts",resting_contacts}, {"stacks",stacks}, {"friction and bounce",friction_and_bounce},
        {"warm-start setting",warm_start_setting}, {"joint anchors and limits",joint_anchor_and_limits},
        {"motors",motors}, {"timing and lifecycle",timing_and_lifecycle}};
    int failed=0;
    for(auto [name,test]:tests) {
        try { test(); std::cout<<"PASS "<<name<<'\n'; }
        catch(const std::exception& e) { ++failed; std::cerr<<"FAIL "<<name<<": "<<e.what()<<'\n'; }
    }
    std::cout<<std::size(tests)-failed<<"/"<<std::size(tests)<<" test groups passed\n";
    return failed ? 1 : 0;
}
