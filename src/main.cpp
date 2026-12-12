#include "engine.h"
#include "raylib.h"

#include <cmath>
#include <string_view>

namespace {
constexpr int screenWidth = 1280, screenHeight = 720;
constexpr float pixelsPerMeter = 80;
constexpr Color background{18, 24, 35, 255};
constexpr Color muted{150, 166, 188, 255};
constexpr Color palette[]{{93, 197, 218, 255}, {248, 180, 99, 255},
                           {152, 166, 248, 255}, {122, 207, 161, 255}};
Vector2 to_screen(Vect2 p) { return {p.x * pixelsPerMeter, screenHeight - p.y * pixelsPerMeter}; }
Vect2 to_world(Vector2 p) { return {p.x / pixelsPerMeter, (screenHeight - p.y) / pixelsPerMeter}; }

RevoluteConstraint& make_scene(World& world) {
    world.clear();
    world.add_box(8, 0.4f, 16, 0.5f, 1, true);
    world.add_box(-0.1f, 4.5f, 0.4f, 9, 1, true);
    world.add_box(16.1f, 4.5f, 0.4f, 9, 1, true);
    for (int i = 0; i < 5; ++i) {
        auto& box = world.add_box(3, 1.12f + i * 0.95f, 0.9f, 0.9f);
        box.restitution = 0;
    }
    auto& ball = world.add_circle(5.4f, 6.3f, 0.4f);
    ball.restitution = 0.7f;
    world.add_circle(6.5f, 4.3f, 0.55f).restitution = 0.4f;
    auto& capsule = world.add_capsule(8, 5.6f, 1.5f, 0.3f, 0.5f);
    capsule.theta = 0.4f;
    capsule.apply_impulse({0.4f, 1}, capsule.pos + Vect2{0.5f, 0});
    auto& ramp = world.add_box(8, 2, 3.5f, 0.25f, 1, true);
    ramp.theta = -0.25f;
    auto& anchor = world.add_circle(12.5f, 6.2f, 0.12f, 1, true);
    anchor.collisionMask = 2;
    auto& arm = world.add_capsule(12.5f, 5, 1.9f, 0.22f, 0.22f);
    arm.theta = -1.57079633f;
    arm.collisionMask = 1;
    auto& hinge = world.add_revolute_constraint(anchor, arm, anchor.pos, -2.6f, -0.5f);
    hinge.set_motor_target_angle(-0.8f, 18, 2, 1);
    return hinge;
}
void draw_body(const Body& b) {
    const Color color = b.is_static() ? Color{69, 85, 106, 255} : palette[b.id() % 4];
    for (const auto& shape : b.shapes()) {
        if (const auto* c = std::get_if<CircleShape>(&shape)) {
            const Vect2 center = b.local_to_world(c->offset);
            DrawCircleV(to_screen(center), c->radius * pixelsPerMeter, color);
            if (b.shapes().size() == 1 && !b.is_static()) {
                DrawLineEx(to_screen(center), to_screen(center + Vect2{c->radius * 0.8f, 0}.rotate(b.theta)),
                           2, Fade(background, 0.5f));
            }
        } else {
            const auto& v = std::get<ConvexPolygonShape>(shape).vertices();
            // The Y flip produces the screen winding expected by Raylib.
            for (std::size_t i = 1; i + 1 < v.size(); ++i)
                DrawTriangle(to_screen(b.local_to_world(v[0])), to_screen(b.local_to_world(v[i])),
                             to_screen(b.local_to_world(v[i + 1])), color);
        }
    }
}
void draw_debug(const World& world) {
    for (const auto& p : world.bodies()) {
        const auto b = p->get_aabb();
        const auto top = to_screen({b.min.x, b.max.y});
        DrawRectangleLinesEx({top.x, top.y, (b.max.x - b.min.x) * pixelsPerMeter,
                              (b.max.y - b.min.y) * pixelsPerMeter}, 1, Fade(GREEN, 0.45f));
        DrawCircleV(to_screen(p->pos), 3, WHITE);
    }
    for (const auto& c : world.contacts()) {
        DrawCircleV(to_screen(c.worldPoint), 4, RED);
        DrawLineEx(to_screen(c.worldPoint), to_screen(c.worldPoint + c.normal * 0.3f), 2, RED);
    }
}
const char* mode_name(Stabilization m) {
    switch (m) {
        case Stabilization::Off: return "OFF";
        case Stabilization::Baumgarte: return "BAUMGARTE";
        case Stabilization::Soft: return "SOFT";
    }
    return "";
}
} // namespace

int main(int argc, char** argv) {
    const bool smokeTest = argc > 1 && std::string_view(argv[1]) == "--smoke-test";
    SetConfigFlags(FLAG_MSAA_4X_HINT);
    InitWindow(screenWidth, screenHeight, "2D Physics | Rigid Body Lab");
    SetTargetFPS(60);
    World world;
    auto* hinge = &make_scene(world);
    bool paused = false, debug = false, speedMotor = false;
    int frames = 0;
    while (!WindowShouldClose()) {
        if (IsKeyPressed(KEY_SPACE)) paused = !paused;
        if (IsKeyPressed(KEY_D)) debug = !debug;
        if (IsKeyPressed(KEY_R)) { hinge = &make_scene(world); speedMotor = false; }
        if (IsKeyPressed(KEY_ONE)) world.settings.mode = Stabilization::Off;
        if (IsKeyPressed(KEY_TWO)) world.settings.mode = Stabilization::Baumgarte;
        if (IsKeyPressed(KEY_THREE)) world.settings.mode = Stabilization::Soft;
        if (IsKeyPressed(KEY_W)) world.settings.warmStarting = !world.settings.warmStarting;
        if (IsKeyPressed(KEY_M)) {
            speedMotor = !speedMotor;
            if (speedMotor) {
                hinge->lowerAngleLimit.reset(); hinge->upperAngleLimit.reset();
                hinge->set_motor_speed(1.3f, 18);
            } else {
                hinge->lowerAngleLimit = -2.6f; hinge->upperAngleLimit = -0.5f;
                hinge->set_motor_target_angle(-0.8f, 18, 2, 1, false);
            }
        }
        const Vect2 mouse = to_world(GetMousePosition());
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && mouse.y > 1 && mouse.y < 8) {
            if (IsKeyDown(KEY_LEFT_SHIFT)) world.add_box(mouse.x, mouse.y, 0.65f, 0.65f);
            else world.add_circle(mouse.x, mouse.y, 0.3f);
        }
        if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
            for (auto it = world.bodies().rbegin(); it != world.bodies().rend(); ++it) {
                if (!(*it)->is_static() && (*it)->contains_point(mouse)) {
                    (*it)->apply_impulse(Vect2{2, 4} * (*it)->mass(), mouse); break;
                }
            }
        }
        if (!paused) world.step(smokeTest ? 1.0 / 60 : GetFrameTime());
        else if (IsKeyPressed(KEY_N)) world.step_fixed(1.0f / 240);

        BeginDrawing();
        ClearBackground(background);
        for (int x = 1; x < 16; ++x) DrawLine(x * 80, 85, x * 80, 665, Color{26, 34, 47, 255});
        for (int y = 1; y < 8; ++y) DrawLine(0, y * 80, screenWidth, y * 80, Color{26, 34, 47, 255});
        for (const auto& b : world.bodies()) draw_body(*b);
        for (const auto& j : world.joints()) {
            DrawCircleV(to_screen(j->bodyA.local_to_world(j->localA)), 6, WHITE);
            DrawCircleV(to_screen(j->bodyB.local_to_world(j->localB)), 3, background);
        }
        if (debug) draw_debug(world);
        DrawRectangle(0, 0, screenWidth, 82, background);
        DrawText("RIGID BODY LAB", 26, 18, 26, RAYWHITE);
        DrawText("Circles, convex polygons, compound capsules & motorized joints", 26, 52, 17, muted);
        DrawText(TextFormat("%s  /  240 Hz  /  %d contacts  /  %s", mode_name(world.settings.mode),
                           static_cast<int>(world.contacts().size()), paused ? "PAUSED" : "RUNNING"), 735, 24, 19, palette[0]);
        DrawText(TextFormat("Warm start: %s   Motor: %s", world.settings.warmStarting ? "on" : "off",
                           speedMotor ? "speed" : "target angle"), 735, 52, 17, muted);
        DrawRectangle(0, 670, screenWidth, 50, background);
        DrawText("Click: circle   Shift+click: box   Right-click: impulse", 26, 677, 16, RAYWHITE);
        DrawText("Space: pause   N: step   R: reset   D: debug   M: motor   W: warm start   1/2/3: solver", 26, 698, 15, muted);
        EndDrawing();
        if (smokeTest && ++frames == 180) {
            Image screenshot = LoadImageFromScreen();
            const bool saved = ExportImage(screenshot, "build/physics-smoke.png");
            UnloadImage(screenshot);
            if (!saved) { CloseWindow(); return 1; }
            break;
        }
    }
    CloseWindow();
    return 0;
}
