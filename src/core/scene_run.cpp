#include "core/scene_run.hpp"

#include <cfloat>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>

#include <glm/glm.hpp>
#include <imgui.h>

#include "core/app_clock.hpp"
#include "core/application.hpp"
#include "core/coordinates.hpp"
#include "core/entity_spawner.hpp"
#include "core/logger.hpp"
#include "core/scene_packets.hpp"
#include "game/expansion_profile.hpp"
#include "game/game_handler.hpp"
#include "rendering/camera_controller.hpp"
#include "rendering/renderer.hpp"
#include "rendering/terrain_manager.hpp"
#include "ui/keybinding_manager.hpp"

namespace wowee::core {

namespace {

constexpr float kFrameSeconds = 1.0f / 60.0f;

/// Who holds the keys, where others can hold the same ones.
constexpr const char* kKeySource = "scene";

/// Frames in a row with nothing new before a place counts as loaded: models
/// arrive a few at a time, with empty frames in between.
constexpr int kSteadyFrames = 10;

/// Frames drawn for a picture, which is the last of them. The GPU judges what is
/// hidden by earlier frames, so the first ones after a cut are not final.
constexpr int kPictureFrames = 4;

/// Frames drawn before anything is loaded: the settings file reaches the
/// renderer while the interface lays itself out.
constexpr int kFirstFrames = 3;

/// A place that is not loaded by now never will be: a software renderer on a
/// busy machine takes a good minute.
constexpr auto kLoadLimit = std::chrono::minutes(8);

glm::vec3 renderPlace(const SceneView& view) {
    return coords::canonicalToRender(coords::serverToCanonical(view.eye));
}

std::pair<int, int> tileOf(const SceneView& view) {
    const glm::vec3 place = renderPlace(view);
    return coords::worldToTile(place.x, place.y);
}

/// Put the player down where the view has them, with the camera behind.
void standPlayer(Application& app, const SceneView& view) {
    auto& renderer = *app.getRenderer();
    auto& control = *renderer.getCameraController();
    control.setDefaultSpawn(renderPlace(view), view.facingDeg, view.pitchDeg);
    control.reset();
    renderer.setCharacterYaw(view.facingDeg);
}

} // namespace

std::unique_ptr<SceneRun> SceneRun::fromEnvironment() {
    const char* path = std::getenv("WOWEE_SCENE");
    if (!path || !*path) return nullptr;

    auto run = std::make_unique<SceneRun>();
    const char* out = std::getenv("WOWEE_SCENE_OUT");
    run->outDir_ = (out && *out) ? out : ".";

    std::ifstream file(path, std::ios::binary);
    if (!file) {
        run->fail(std::string("cannot open ") + path);
        return run;
    }
    const std::string text{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
    std::string error;
    if (auto scene = parseScene(text, error)) {
        run->scene_ = std::move(*scene);
    } else {
        run->fail(std::string(path) + ": " + error);
    }
    return run;
}

bool SceneRun::fail(const std::string& why) {
    LOG_ERROR("Scene run: ", why);
    outcome_ = Outcome::Failed;
    return false;
}

void SceneRun::begin(Application& app) {
    if (outcome_ == Outcome::Failed) return;
    auto* game = app.getGameHandler();
    if (!game || !app.getRenderer() || !app.getAssetInventory().anyUsable()) {
        fail("there is no game data to draw");
        return;
    }
    // The packets of a scene are laid out and numbered the way WotLK does it.
    const auto* registry = app.getExpansionRegistry();
    const auto* expansion = registry ? registry->getActive() : nullptr;
    if (expansion && expansion->id != "wotlk") {
        fail("a scene needs the data of WotLK, and this is " + expansion->name);
        return;
    }
    const SceneView& first = scene_.views.front();
    viewStarted_ = std::chrono::steady_clock::now();
    setTestClock(0.0);
    go(Stage::Entering, kFirstFrames);
    game->connectOffline();
    game->requestCharacterList();
    game->receiveOffline(characterList(scene_));
    game->update(kFrameSeconds);
    game->selectCharacter(sceneGuid(scene_, scene_.player.name));
    game->receiveOffline(arrival(scene_));
    // The hour comes before anything is drawn. Until then the light goes by the
    // computer's clock, and mist and FSR 3 would carry that into the pictures.
    for (const auto& packet : packetsForView({}, first)) game->receiveOffline(packet);
    // Now, so that the main loop finds a world to load, as after a real login.
    game->update(kFrameSeconds);
}

void SceneRun::go(Stage stage, int frames) {
    stage_ = stage;
    framesLeft_ = frames;
}

float SceneRun::beginFrame() {
    // All frames drawn for a picture are of the same moment.
    if (stage_ == Stage::Drawing) return 0.0f;
    advanceTestClock(kFrameSeconds);
    return kFrameSeconds;
}

void SceneRun::giveInput() const {
    for (const std::string& command : held_) {
        ui::KeybindingManager::getInstance().setVirtualCommand(command, kKeySource, true);
    }
    if (!scene_.interface) return;
    const auto& mouse = scene_.views[viewIndex_].mouse;
    auto& io = ImGui::GetIO();
    if (mouse) io.AddMousePosEvent(mouse->x, mouse->y);
    else io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);  // nowhere, as ImGui says it
    io.AddMouseButtonEvent(ImGuiMouseButton_Right, click_);
}

bool SceneRun::wantsDrawing() const {
    return stage_ == Stage::Entering || stage_ == Stage::Drawing ||
           (stage_ == Stage::Passing && scene_.interface);
}

void SceneRun::startView(Application& app) {
    const SceneView& view = scene_.views[viewIndex_];
    rendering::Renderer::FixedView fixed;
    fixed.eye = renderPlace(view);
    fixed.yawDeg = view.facingDeg;
    fixed.pitchDeg = view.pitchDeg;
    fixed.fovDeg = view.fovDeg;
    fixed.thirdPerson = view.thirdPerson;
    fixed.withInterface = scene_.interface;
    app.getRenderer()->setFixedView(fixed);
    if (view.thirdPerson && !view.follows) standPlayer(app, view);
    if (viewIndex_ > 0 && tileOf(view) != tileOf(scene_.views[viewIndex_ - 1])) {
        app.getRenderer()->getTerrainManager()->reload();
    }

    auto& game = *app.getGameHandler();
    for (const auto& packet : packetsForView(scene_, view)) game.receiveOffline(packet);

    for (const std::string& command : held_) {
        ui::KeybindingManager::getInstance().setVirtualCommand(command, kKeySource, false);
    }
    held_.clear();

    viewStarted_ = std::chrono::steady_clock::now();
    steadyFrames_ = 0;
    go(Stage::Loading);
    if (view.follows) startTime(app);  // it is all there
}

void SceneRun::startTime(Application& app) {
    const SceneView& view = scene_.views[viewIndex_];
    auto& game = *app.getGameHandler();
    // Not before: the game drops a target that has not appeared yet.
    game.setTarget(sceneGuid(scene_, view.target));
    if (!view.follows) {
        setTestClock(0.0);
        app.getRenderer()->restartSceneClocks();
        if (view.thirdPerson) standPlayer(app, view);
    }
    for (const auto& packet : packetsDuringView(scene_, view)) game.receiveOffline(packet);
    for (const std::string& key : view.keys) {
        held_.push_back(ui::KeybindingManager::getInstance().commandForKey(key));
        if (held_.back().empty()) throw std::invalid_argument("the key '" + key + "' does nothing");
    }
    click_ = view.rightClick;
    go(Stage::Passing, static_cast<int>(std::lround(view.seconds / kFrameSeconds)));
}

bool SceneRun::isSettled(Application& app) {
    auto& renderer = *app.getRenderer();
    const size_t instances = renderer.getSceneInstanceCount();
    const auto* spawner = app.getEntitySpawner();
    const bool quiet = renderer.getSceneState() == rendering::StreamState::Complete &&
                       !(spawner && spawner->hasWorkPending()) && instances == lastInstances_;
    lastInstances_ = instances;
    steadyFrames_ = quiet ? steadyFrames_ + 1 : 0;
    return steadyFrames_ >= kSteadyFrames;
}

bool SceneRun::endFrame(Application& app) {
    if (outcome_ != Outcome::Running) return false;

    const auto elapsed = std::chrono::steady_clock::now() - viewStarted_;
    const SceneView& view = scene_.views[viewIndex_];
    if (elapsed > kLoadLimit && (stage_ == Stage::Entering || stage_ == Stage::Loading)) {
        return fail("view '" + view.name + "' did not finish loading");
    }
    if (app.getState() != AppState::IN_GAME) return true;

    try {
        switch (stage_) {
            case Stage::Entering:
                if (--framesLeft_ > 0) return true;
                for (const auto& packet : packetsForThings(scene_)) {
                    app.getGameHandler()->receiveOffline(packet);
                }
                startView(app);
                return true;
            case Stage::Loading:
                if (app.getRenderer()->getSceneState() == rendering::StreamState::Failed) {
                    return fail("view '" + view.name + "': a terrain tile did not load");
                }
                if (isSettled(app)) startTime(app);
                return true;
            case Stage::Passing:
                click_ = false;
                if (--framesLeft_ <= 0) go(Stage::Drawing, kPictureFrames);
                return true;
            case Stage::Drawing:
                if (--framesLeft_ > 0) return true;
                break;
        }

        const auto file = std::filesystem::path(outDir_) / (view.name + ".png");
        if (!app.getRenderer()->captureScreenshot(file.string())) return fail("cannot write " + file.string());
        LOG_WARNING("Scene run: ", file.string(), " after ",
                    std::chrono::duration<float>(elapsed).count(), " s, ",
                    app.getRenderer()->getSceneInstanceCount(), " models");

        if (++viewIndex_ == scene_.views.size()) {
            outcome_ = Outcome::Done;
            return false;
        }
        startView(app);
        return true;
    } catch (const std::exception& e) {
        return fail("view '" + scene_.views[viewIndex_].name + "': " + e.what());
    }
}

} // namespace wowee::core
