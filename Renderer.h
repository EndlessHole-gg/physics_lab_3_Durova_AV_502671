#pragma once
#include <SDL2/SDL.h>

#include <algorithm>
#include <cmath>

#include "Physics.h"

inline void drawFilledCircle(SDL_Renderer* ren, float cx, float cy, float r) {
  int ir = int(std::lround(r));
  for (int dy = -ir; dy <= ir; ++dy) {
    float yf = float(dy);
    float dx = std::sqrt(std::max(0.0f, r * r - yf * yf));
    SDL_RenderDrawLine(ren, int(std::lround(cx - dx)),
                       int(std::lround(cy + dy)), int(std::lround(cx + dx)),
                       int(std::lround(cy + dy)));
  }
}

inline void renderSim(SDL_Renderer* ren, const SimState& s) {
  int w = 0, h = 0;
  SDL_GetRendererOutputSize(ren, &w, &h);
  int m = int(s.margin);

  SDL_SetRenderDrawColor(ren, 38, 52, 50, 255);
  SDL_RenderClear(ren);

  SDL_SetRenderDrawColor(ren, 15, 20, 22, 255);
  SDL_Rect arena{m, m, w - 2 * m, h - 2 * m};
  SDL_RenderFillRect(ren, &arena);

  SDL_SetRenderDrawColor(ren, 45, 212, 145, 255);
  SDL_Rect wallRect{int(s.thinWall.x), int(s.thinWall.y), int(s.thinWall.w),
                    int(s.thinWall.h)};
  SDL_RenderFillRect(ren, &wallRect);

  SDL_SetRenderDrawColor(ren, 130, 145, 152, 255);
  for (const auto& st : s.statics)
    drawFilledCircle(ren, st.pos.x, st.pos.y, st.r);

  SDL_SetRenderDrawColor(ren, 170, 140, 255, 255);
  for (const auto& b : s.normal60) drawFilledCircle(ren, b.pos.x, b.pos.y, b.r);

  SDL_SetRenderDrawColor(ren, 255, 130, 60, 255);
  for (const auto& b : s.fast240) drawFilledCircle(ren, b.pos.x, b.pos.y, b.r);

  SDL_RenderPresent(ren);
}
