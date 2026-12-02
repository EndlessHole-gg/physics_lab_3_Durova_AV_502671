#define SDL_MAIN_HANDLED
#define NOMINMAX
#include <SDL2/SDL.h>
#include <conio.h>
#include <windows.h>

#include <chrono>
#include <iomanip>
#include <iostream>

#include "Physics.h"
#include "Renderer.h"

inline const char* modeName(SimMode m) {
  if (m == SimMode::DISCRETE) return "DISCRETE ";
  if (m == SimMode::CCD) return "CCD      ";
  return "MULTIRATE";
}

inline void handleKey(char key, SimState& sim, bool& running, bool& paused,
                      int w, int h) {
  if (key == 27)
    running = false;
  else if (key == ' ')
    paused = !paused;
  else if (key == '1') {
    sim.mode = SimMode::DISCRETE;
    initSim(sim, w, h);
  } else if (key == '2') {
    sim.mode = SimMode::CCD;
    initSim(sim, w, h);
  } else if (key == '3') {
    sim.mode = SimMode::MULTIRATE;
    initSim(sim, w, h);
  } else if (key == 'r' || key == 'R') {
    initSim(sim, w, h);
  } else if (key == 'f' || key == 'F') {
    sim.fastAt240 = !sim.fastAt240;
  } else if (key == 'g' || key == 'G') {
    sim.gravity = (sim.gravity == 0.0f) ? 500.0f : 0.0f;
  } else if (key == 'c' || key == 'C') {
    if (sim.restitution < 0.6f)
      sim.restitution = 0.85f;
    else if (sim.restitution < 0.95f)
      sim.restitution = 1.0f;
    else
      sim.restitution = 0.5f;
    applyRestitution(sim);
  }
}

int main(int argc, char* argv[]) {
  (void)argc;
  (void)argv;

  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    std::cout << "SDL_Init error: " << SDL_GetError() << "\n";
    return 1;
  }

  const int W = 900;
  const int H = 600;
  SDL_Window* win =
      SDL_CreateWindow("Lab 3 - 2D Physics", SDL_WINDOWPOS_CENTERED,
                       SDL_WINDOWPOS_CENTERED, W, H, SDL_WINDOW_SHOWN);
  SDL_Renderer* ren = SDL_CreateRenderer(
      win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);

  HANDLE hConsole = GetStdHandle(STD_OUTPUT_HANDLE);

  SimState sim;
  initSim(sim, W, H);

  auto prev = std::chrono::high_resolution_clock::now();
  bool running = true;
  bool paused = false;
  SDL_Event e;

  float printTimer = 0.0f;
  int frameCount = 0;
  double physSum = 0.0;
  double renderSum = 0.0;
  int sumSteps60 = 0;
  int sumSteps240 = 0;
  int sumCcdIters = 0;

  while (running) {
    while (SDL_PollEvent(&e)) {
      if (e.type == SDL_QUIT) running = false;
      if (e.type == SDL_KEYDOWN) {
        SDL_Keycode k = e.key.keysym.sym;
        if (k == SDLK_ESCAPE)
          handleKey(27, sim, running, paused, W, H);
        else if (k == SDLK_SPACE)
          handleKey(' ', sim, running, paused, W, H);
        else if (k == SDLK_1)
          handleKey('1', sim, running, paused, W, H);
        else if (k == SDLK_2)
          handleKey('2', sim, running, paused, W, H);
        else if (k == SDLK_3)
          handleKey('3', sim, running, paused, W, H);
        else if (k == SDLK_r)
          handleKey('r', sim, running, paused, W, H);
        else if (k == SDLK_f)
          handleKey('f', sim, running, paused, W, H);
        else if (k == SDLK_g)
          handleKey('g', sim, running, paused, W, H);
        else if (k == SDLK_c)
          handleKey('c', sim, running, paused, W, H);
      }
    }

    while (_kbhit()) {
      char ch = char(_getch());
      handleKey(ch, sim, running, paused, W, H);
    }

    auto now = std::chrono::high_resolution_clock::now();
    float dt = std::chrono::duration<float>(now - prev).count();
    prev = now;

    if (!paused) {
      stepSim(sim, dt, W, H);
    } else {
      sim.physMs = 0.0;
      sim.steps60 = 0;
      sim.steps240 = 0;
      sim.ccdIters = 0;
    }

    auto r0 = std::chrono::high_resolution_clock::now();
    renderSim(ren, sim);
    auto r1 = std::chrono::high_resolution_clock::now();
    double renderMs =
        std::chrono::duration<double, std::milli>(r1 - r0).count();

    printTimer += dt;
    ++frameCount;
    physSum += sim.physMs;
    renderSum += renderMs;
    sumSteps60 += sim.steps60;
    sumSteps240 += sim.steps240;
    sumCcdIters += sim.ccdIters;

    if (printTimer >= 0.3f) {
      double fps = frameCount / printTimer;
      double avgPhys = (sumSteps60 > 0) ? (physSum / sumSteps60) : 0.0;
      double avgRender = renderSum / frameCount;
      double substepsPer60 =
          (sumSteps60 > 0) ? (double(sumSteps240) / sumSteps60) : 0.0;
      double ccdPerStep =
          (sumSteps60 > 0) ? (double(sumCcdIters) / sumSteps60) : 0.0;

      SetConsoleCursorPosition(hConsole, {0, 0});

      std::cout << std::fixed << "MODE: " << modeName(sim.mode)
                << "  [1] discrete  [2] ccd  [3] multirate"
                << (paused ? " [PAUSED]  " : "           ") << "\n"
                << "fps " << std::setprecision(1) << fps << " | physics "
                << std::setprecision(4) << avgPhys << " ms"
                << " | render " << std::setprecision(2) << avgRender
                << " ms          \n"
                << "bodies: normal=" << sim.normal60.size()
                << " fast=" << sim.fast240.size()
                << " static=" << sim.statics.size() << "          \n"
                << "240Hz substeps per 60Hz step: " << substepsPer60
                << " | CCD iters/step: " << ccdPerStep << "          \n"
                << "restitution " << sim.restitution << " [C]"
                << " | gravity " << int(sim.gravity) << " [G]"
                << " | tunnel events: " << sim.tunnelEvents << "          \n"
                << "R reset | Space pause | F projectiles "
                << (sim.fastAt240 ? "240Hz" : "60Hz ")
                << " | Esc quit          \n";

      printTimer = 0.0f;
      frameCount = 0;
      physSum = 0.0;
      renderSum = 0.0;
      sumSteps60 = 0;
      sumSteps240 = 0;
      sumCcdIters = 0;
    }
  }

  SDL_DestroyRenderer(ren);
  SDL_DestroyWindow(win);
  SDL_Quit();
  return 0;
}
