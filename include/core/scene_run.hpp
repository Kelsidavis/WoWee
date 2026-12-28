#pragma once

// Pictures of the world with nobody at the keyboard and no server.
//
//   WOWEE_SCENE=<scene.json> WOWEE_SCENE_OUT=<directory> wowee
//
// The client starts, stands in the world the file names, waits until all of it
// is loaded, writes one PNG per view and quits. The exit code says whether every
// picture was written.
//
// The same build on the same machine writes the same pictures every time: a
// frame is a sixtieth of a second however long it took, and the scene's clocks
// and random numbers start over before each picture.
//
// tests/render/ runs this over its scenes and checks what comes out.

#include <chrono>
#include <memory>
#include <string>
#include <vector>

#include "core/scene_file.hpp"

namespace wowee::core {

class Application;

class SceneRun {
public:
    /// The run WOWEE_SCENE asks for, or null in a client somebody plays.
    /// A file that cannot be read gives a run that has already failed.
    static std::unique_ptr<SceneRun> fromEnvironment();

    /// Before the main loop: step into the world.
    void begin(Application& app);

    /// The length of the coming frame, in seconds.
    float beginFrame();
    /// The view's keys and mouse, between a frame's start and what reads them.
    void giveInput() const;

    /// Whether the coming frame is worth drawing. Not while a place loads: that
    /// takes many frames, and a software renderer a second for each. While time
    /// passes only with the interface, whose own time needs drawn frames.
    [[nodiscard]] bool wantsDrawing() const;

    /// Whether the interface is loaded and in the pictures.
    [[nodiscard]] bool wantsInterface() const { return scene_.interface; }

    /// After a frame, drawn or not. False when the run is over.
    bool endFrame(Application& app);

    /// Whether the run ended with every picture written.
    [[nodiscard]] bool succeeded() const { return outcome_ == Outcome::Done; }

private:
    enum class Outcome { Running, Done, Failed };
    /// What the frames are for. Each view goes from Loading to Drawing.
    enum class Stage {
        Entering,  ///< the first few in the world
        Loading,   ///< until all of the view is there
        Passing,   ///< world time before the picture
        Drawing,   ///< of the moment the picture is taken in
    };

    bool fail(const std::string& why);
    /// Point the camera at the view that is next, and wait for it from here.
    void startView(Application& app);
    /// Start the view's clocks and what happens in it.
    void startTime(Application& app);
    void go(Stage stage, int frames = 0);
    [[nodiscard]] bool isSettled(Application& app);

    Scene scene_;
    std::string outDir_;
    Outcome outcome_ = Outcome::Running;

    Stage stage_ = Stage::Entering;
    int framesLeft_ = 0;          ///< of the stage, where that is known
    bool click_ = false;          ///< in the coming frame
    std::vector<std::string> held_;  ///< what the keys of the view are bound to
    size_t viewIndex_ = 0;
    int steadyFrames_ = 0;        ///< frames with everything loaded and nothing added
    size_t lastInstances_ = 0;
    std::chrono::steady_clock::time_point viewStarted_{};
};

} // namespace wowee::core
