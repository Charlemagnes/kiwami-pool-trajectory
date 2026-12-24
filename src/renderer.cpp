#include "renderer.h"
#include "config.h"
#include "game_data.h"
#include <imgui.h>
#include <Windows.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

namespace kpt {
namespace {
std::string toast; ULONGLONG toastTime{};
const char* RulesName(uint8_t rules){switch(rules){case 0:return "Nine-Ball";case 1:return "Rotation";case 2:return "Eight-Ball";case 3:return "Four-Ball";case 4:return "Puzzle/Trick";default:return "Unknown";}}
Vec3 world(Vec2 p,float y,Vec3 o){return {p.x+o.x,y+o.y,p.z+o.z};}
void line(ImDrawList* dl,const PoolFrameSnapshot& s,Vec3 a,Vec3 b,float w,float h,ImU32 color,float thickness){ScreenPoint x{},y{};if(ProjectSegmentClipped(s.viewProj,a,b,w,h,x,y)){dl->AddLine({x.x,x.y},{y.x,y.y},IM_COL32(0,0,0,180),thickness+2);dl->AddLine({x.x,x.y},{y.x,y.y},color,thickness);}}
void dashed(ImDrawList* dl,const PoolFrameSnapshot& s,Vec3 a,Vec3 b,float w,float h,ImU32 color,float thickness){float dx=b.x-a.x,dy=b.y-a.y,dz=b.z-a.z,len=std::sqrt(dx*dx+dy*dy+dz*dz);if(len<1e-6f)return; for(float t=0;t<len;t+=.055f){float u=t/len,v=std::min(t+.03f,len)/len;line(dl,s,{a.x+dx*u,a.y+dy*u,a.z+dz*u},{a.x+dx*v,a.y+dy*v,a.z+dz*v},w,h,color,thickness);}}
void circle(ImDrawList* dl,const PoolFrameSnapshot& s,Vec2 p,float y,float radius,float w,float h,ImU32 color,float thickness){for(int i=0;i<32;++i){float a=6.2831853f*i/32,b=6.2831853f*(i+1)/32;line(dl,s,world({p.x+radius*std::cos(a),p.z+radius*std::sin(a)},y,s.tableOrigin),world({p.x+radius*std::cos(b),p.z+radius*std::sin(b)},y,s.tableOrigin),w,h,color,thickness);}}
}
void NotifyToast(const char* message){toast=message?message:"";toastTime=GetTickCount64();}
void RenderPoolOverlay(ImDrawList* dl,float w,float h){
 auto cfg=GetConfig(); auto elapsed=GetTickCount64()-toastTime;
 if(cfg.showStatusToast&&!toast.empty()&&elapsed<2500){float alpha=elapsed>2000?(2500-elapsed)/500.0f:1.0f; ImVec2 size=ImGui::CalcTextSize(toast.c_str()); dl->AddRectFilled({12,12},{size.x+36,size.y+26},IM_COL32(15,18,23,(int)(220*alpha)),8); dl->AddText({24,19},IM_COL32(255,255,255,(int)(255*alpha)),toast.c_str());}
 if(!cfg.enabled&&!cfg.debugView)return; PoolFrameSnapshot s{};if(!GetLatestSnapshot(s))return;
 TrajectoryResult result{}; float y=s.cueIdx<16&&s.balls[s.cueIdx].active?s.balls[s.cueIdx].y:kBallCenterY;
 if(cfg.enabled){result=ComputeTrajectory(s.balls,s.cueIdx,s.aimDir,s.rules,cfg.trajectory);
  for(const auto& seg:result.segments){uint32_t c=cfg.colors.cuePath;bool dash=false;switch(seg.kind){case SegmentKind::CueScratch:c=cfg.colors.scratchWarning;dash=true;break;case SegmentKind::CueDeflection:c=seg.leadsToPocket?cfg.colors.pocketHit:cfg.colors.cueDeflection;dash=true;break;case SegmentKind::CaromCueHit:c=cfg.colors.pocketHit;dash=true;break;case SegmentKind::ObjectBall:c=seg.leadsToPocket?cfg.colors.pocketHit:cfg.colors.objectPath;break;case SegmentKind::ObjectDeflection: c = seg.leadsToPocket ? cfg.colors.pocketHit : cfg.colors.objectPath; dash = true; break;case SegmentKind::ComboBall:c=seg.leadsToPocket?cfg.colors.pocketHit:cfg.colors.comboPath;break;default:break;} auto a=world(seg.start,y,s.tableOrigin),b=world(seg.end,y,s.tableOrigin);if(dash)dashed(dl,s,a,b,w,h,RgbaToImU32(c),cfg.lineThickness);else line(dl,s,a,b,w,h,RgbaToImU32(c),cfg.lineThickness);}
  for(const auto& g:result.ghostBalls)circle(dl,s,g.pos,y,g.radius,w,h,RgbaToImU32(g.leadsToPocket?cfg.colors.pocketHit:cfg.colors.ghostBall),std::max(1.0f,cfg.lineThickness-0.5f));
  for(const auto& p:result.pocketHighlights)circle(dl,s,p.center,y,p.radius,w,h,RgbaToImU32(p.isScratch?cfg.colors.scratchWarning:cfg.colors.pocketHit),cfg.lineThickness+2.5f);
  if(result.cueScratchWarning){const char* text="SCRATCH WARNING";auto size=ImGui::CalcTextSize(text);dl->AddRectFilled({w/2-size.x/2-10,18},{w/2+size.x/2+10,42},IM_COL32(90,10,10,220),5);dl->AddText({w/2-size.x/2,23},IM_COL32_WHITE,text);}
 }
 if(cfg.debugView){for(const auto& rail:GetTableRails(s.rules))line(dl,s,world(rail.a,kBallCenterY,s.tableOrigin),world(rail.b,kBallCenterY,s.tableOrigin),w,h,IM_COL32(255,220,0,255),1.5f);for(const auto& p:GetTablePockets(s.rules))circle(dl,s,p.center,kBallCenterY,p.radius,w,h,IM_COL32(0,220,255,255),1.0f);
 int active=0;for(const auto& ball:s.balls)if(ball.active){++active;float x{},z{};if(WorldToScreen(s.viewProj,world(ball.pos,ball.y,s.tableOrigin),w,h,x,z)){char label[8];std::snprintf(label,sizeof(label),"%u",ball.number);dl->AddCircleFilled({x,z},3,IM_COL32_WHITE);dl->AddText({x+5,z-5},IM_COL32_WHITE,label);}}
 if(s.nativeSampleCount){float x{},z{};Vec3 p{s.nativeEndpointLocal.x+s.tableOrigin.x,s.nativeEndpointLocal.y+s.tableOrigin.y,s.nativeEndpointLocal.z+s.tableOrigin.z};if(WorldToScreen(s.viewProj,p,w,h,x,z)){dl->AddLine({x-5,z-5},{x+5,z+5},IM_COL32(255,30,30,255),2);dl->AddLine({x-5,z+5},{x+5,z-5},IM_COL32(255,30,30,255),2);}}
 char text[900];std::snprintf(text,sizeof(text),"Rules: %s (%u)\nPlayer: %u  kind: %s (%u)\nNative visible: %s\nCue: %u  yaw: %.1f deg\nAim: %.3f, %.3f\nNative: %.3f, %.3f  dot: %.3f (%s)\nEnglish: %.3f, %.3f\nActive balls: %d\nOrigin: %.3f, %.3f, %.3f\nSegments: %zu\nYawHex: 0x%08X  dYaw: %+.5f deg/f  ovh:%u\ndBall: %.6f  dCam: %.6f  driftF: %u",RulesName(s.rules),s.rules,s.currentPlayer,s.playerKind==0?"Human":"CPU",s.playerKind,s.nativeVisible?"yes":"no",s.cueIdx,s.aimYaw*57.2957795f,s.aimDir.x,s.aimDir.z,s.nativeDir.x,s.nativeDir.z,s.aimDir.x*s.nativeDir.x+s.aimDir.z*s.nativeDir.z,s.hasNativeDir?"valid":"none",s.englishX,s.englishY,active,s.tableOrigin.x,s.tableOrigin.y,s.tableOrigin.z,result.segments.size(),s.aimYawBits,s.deltaYawDeg,s.simFlags1100,s.maxBallDelta,s.maxCamDelta,s.driftFrames);auto size=ImGui::CalcTextSize(text);dl->AddRectFilled({w-size.x-28,12},{w-12,size.y+28},IM_COL32(12,15,20,220),6);dl->AddText({w-size.x-20,20},IM_COL32_WHITE,text);
 }
}
}
