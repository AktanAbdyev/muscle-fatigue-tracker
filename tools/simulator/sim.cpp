// Мини-симулятор ATmega328P @16 МГц: ядро, Timer0 OVF, Timer1 CTC, ADC, USART, TWI + SSD1306
// sim <fw.hex> <секунды> <сценарий> <префикс> [t:символ ...] [snap:t ...]
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cstdint>
#include <cmath>
#include <string>
#include <vector>
#include <algorithm>
using namespace std;
typedef uint8_t u8; typedef uint16_t u16; typedef uint64_t u64;
const double F = 16e6;
u16 fl[16384]; u8 m[0x900]; u16 pc; u64 cyc; u8 C,Z,N,V,S,H,T,I; int iDelay;
#define SPv (m[0x5D] | (m[0x5E] << 8))
string scen;
// --- сигнал
double ph[3]; double lastT[3] = {-1,-1,-1};
double gauss(){ double s=0; for(int i=0;i<12;i++) s+=rand()/(double)RAND_MAX; return s-6; }
int signal_(int ch, double t){
  double v = 315 + 1.2*gauss();
  if (scen!="nomains") v += 20*sin(2*M_PI*50*t+ch) + 6*sin(2*M_PI*150*t);
  double t0=3, t1=45; double dt = lastT[ch]<0?0:t-lastT[ch]; lastT[ch]=t;
  if (t>=t0 && t<t1){ double k=(t-t0)/(t1-t0);
    double f = ch==1?85:90-20*k, a = ch==2?60-40*k:60; ph[ch]+=2*M_PI*f*dt; v += a*sin(ph[ch]); }
  if (scen=="sat" && ch==0 && t>50 && t<54) v=0;
  // второй подход: base - мышца восстановилась (88 Гц), tired - нет (76 Гц)
  if (t>=56 && t<70) { ph[ch]+=2*M_PI*(scen=="tired"?76:88)*dt; v+=50*sin(ph[ch]); }
  int r=(int)lround(v); return r<0?0:r>1023?1023:r;
}
// --- периферия
u64 nT0=16384, nT1=~0ull, nAdc=~0ull, nTx=~0ull, nTwi=~0ull; int adcVal; bool adcFirst=true;
bool txBusy=false; int txBuf=-1; u8 txShift; string ser;
struct Rx{u64 c;u8 b;}; vector<Rx> rx; size_t rxi=0;
vector<double> iv; u64 lastAdc0=0; u64 sampN=0; vector<u64> perSec;
int twState=0; // 0 idle 1 адрес 2 данные 3 nack
bool twiStop=false; u8 twiNext;
bool oledHere(){ double t=cyc/F; if(scen=="nooled") return false; if(scen=="unplug") return !(t>10&&t<17.3); if(scen=="stuck") return true; return true; }
u8 gram[8][128]; int op,oc; int ctrl=-1; int argLeft=0; bool dispOn=false; u64 badCmd=0, frames=0, twBytes=0, overlap=0, maxBusy=0, tSample=0, worstLag=0;
void oledCmd(u8 b){ if(argLeft){argLeft--;return;}
  if(b>=0xB0&&b<=0xB7) op=b&7; else if(b<=0x0F) oc=(oc&0xF0)|b; else if(b>=0x10&&b<=0x1F) oc=(oc&0x0F)|((b&0xF)<<4);
  else if(b==0xD5||b==0xA8||b==0xD3||b==0x8D||b==0x20||b==0xDA||b==0x81||b==0xD9||b==0xDB) argLeft=1;
  else if(b==0xAF) dispOn=true; else if(b==0xAE) dispOn=false;
  else if((b>=0x40&&b<=0x7F)||b==0xA0||b==0xA1||b==0xC0||b==0xC8||b==0xA4||b==0xA6||b==0x2E) {} else badCmd++; }
void oledByte(u8 b){ if(ctrl<0){ctrl=b;argLeft=0;return;} if(ctrl==0) oledCmd(b); else { gram[op][oc&127]=b; oc=(oc+1)&127; if(op==7&&oc==0) frames++; } }
void startAdc(){ if(nAdc!=~0ull) return; if(nTwi!=~0ull) overlap++; int ch=m[0x7C]&7; double t=cyc/F;
  if(ch==0){ if(lastAdc0) iv.push_back((cyc-lastAdc0)/16.0); lastAdc0=cyc; size_t s=(size_t)t; if(perSec.size()<=s) perSec.resize(s+1); perSec[s]++; }
  adcVal = ch<3?signal_(ch,t):0; nAdc=cyc+(adcFirst?25:13)*128; adcFirst=false; }
void txByteTime(){ int ub=m[0xC4]|((m[0xC5]&15)<<8); int d=(m[0xC0]&2)?8:16; nTx=cyc+(u64)10*d*(ub+1); }
u8 rd(u16 a){ a&=0xFFFF; if(a>=0x900) {fprintf(stderr,"чтение %04x pc=%04x\n",a,pc*2);exit(3);}
  if(a==0x46) return (cyc/64)&255;
  if(a==0x84){ u16 t=nT1==~0ull?0:(u16)((m[0x88]|(m[0x89]<<8))+1-(nT1-cyc+7)/8); m[0x85]=t>>8; return t&255; }
  if(a==0x5F) return C|Z<<1|N<<2|V<<3|S<<4|H<<5|T<<6|I<<7;
  if(a==0xC6){ m[0xC0]&=~0x80; return m[0xC6]; }
  return m[a]; }
void wr(u16 a,u8 v){ if(a>=0x900){fprintf(stderr,"запись %04x pc=%04x\n",a,pc*2);exit(3);}
  switch(a){
   case 0x5F: C=v&1;Z=v>>1&1;N=v>>2&1;V=v>>3&1;S=v>>4&1;H=v>>5&1;T=v>>6&1; if(!I&&(v>>7)) iDelay=1; I=v>>7; return;
   case 0x35: case 0x36: case 0x37: m[a]&=~v; return;
   case 0x46: return;
   case 0x6F: m[a]=v; if(v&2){ nT1=cyc+(u64)((m[0x88]|(m[0x89]<<8))+1)*8; } return;
   case 0x7A: { u8 old=m[a]; u8 f=old&0x10; if(v&0x10) f=0; m[a]=(v&~0x50)|f|((old|v)&0x40); if(!(v&0x80)){m[a]&=~0x40;nAdc=~0ull;} else if(v&0x40) startAdc(); return; }
   case 0x78: case 0x79: return;
   case 0xC0: m[a]=(m[a]&0xBC)|(v&3); if(v&0x40) m[a]&=~0x40; return;
   case 0xC6: if(!txBusy){txBusy=true;txShift=v;txByteTime();} else { txBuf=v; m[0xC0]&=~0x20; } return;
   case 0xB9: m[a]=(m[a]&0xF8)|(v&3); return;
   case 0xBC: { u8 old=m[a];
     m[a]=(v&0x7F)|(old&0x80);
     if(!(v&4)){ m[a]=v&0x7F; nTwi=~0ull; twState=0; ctrl=-1; return; }
     if(v&0x80){ m[a]&=0x7F; int bit=16+2*m[0xB8]; if(scen=="stuck"&&cyc>10*16000000ull&&cyc<13*16000000ull){ nTwi=~0ull; return; }
       twBytes++; if(nAdc!=~0ull) overlap++;
       if(v&0x10){ twiStop=true; nTwi=cyc+2*bit; ctrl=-1; twState=0; }
       else if(v&0x20){ twiStop=false; twiNext=twState?0x10:0x08; twState=1; nTwi=cyc+2*bit; ctrl=-1; }
       else { twiStop=false; nTwi=cyc+9*bit; u8 d=m[0xBB];
         if(twState==1){ bool ok=oledHere()&&d==(0x3C<<1)&&!(scen=="slow"&&m[0xB8]<72); twiNext=ok?0x18:0x20; twState=ok?2:3; }
         else if(twState==2&&oledHere()){ oledByte(d); twiNext=0x28; } else twiNext=0x30; } }
     return; }
  }
  m[a]=v; }
void push8(u8 v){ u16 s=SPv; wr(s,v); s--; m[0x5D]=s; m[0x5E]=s>>8; }
u8 pop8(){ u16 s=SPv+1; m[0x5D]=s; m[0x5E]=s>>8; return rd(s); }
void pushpc(){ push8(pc&255); push8(pc>>8); }
void poppc(){ u8 h=pop8(); u8 l=pop8(); pc=(h<<8)|l; }
bool irq(int vec){ pushpc(); I=0; pc=vec*2; cyc+=5; return true; }
void events(){
  while(cyc>=nT0){ m[0x35]|=1; nT0+=16384; }
  while(cyc>=nT1){ m[0x36]|=2; nT1+=(u64)((m[0x88]|(m[0x89]<<8))+1)*8; }
  if(cyc>=nAdc){ nAdc=~0ull; m[0x78]=adcVal; m[0x79]=adcVal>>8; m[0x7A]=(m[0x7A]&~0x40)|0x10; }
  if(cyc>=nTx){ ser+=(char)txShift; if(txBuf>=0){txShift=txBuf;txBuf=-1;m[0xC0]|=0x20;nTx=cyc;txByteTime();} else {txBusy=false;nTx=~0ull;m[0xC0]|=0x40;} }
  if(cyc>=nTwi){ nTwi=~0ull; if(twiStop) m[0xBC]&=~0x10; else { m[0xBC]|=0x80; m[0xB9]=(m[0xB9]&3)|twiNext; } }
  if(rxi<rx.size()&&cyc>=rx[rxi].c){ m[0xC6]=rx[rxi].b; m[0xC0]|=0x80; rxi++; }
}
void interrupts_(){ if(!I) return; if(iDelay){iDelay=0;return;}
  if((m[0x36]&2)&&(m[0x6F]&2)){ m[0x36]&=~2; irq(11); }
  else if((m[0x35]&1)&&(m[0x6E]&1)){ m[0x35]&=~1; irq(16); }
  else if((m[0xC0]&0x80)&&(m[0xC1]&0x80)) irq(18);
  else if((m[0xC0]&0x20)&&(m[0xC1]&0x20)) irq(19);
  else if((m[0x7A]&0x18)==0x18){ m[0x7A]&=~0x10; irq(21); }
}
void fS(){S=N^V;}
u8 add(u8 a,u8 b,u8 c){ u16 r=a+b+c; u8 q=r; H=((a&15)+(b&15)+c)>15; C=r>255; V=((a^q)&(b^q))>>7; N=q>>7; Z=q==0; fS(); return q; }
u8 sub(u8 a,u8 b,u8 c,bool kz){ u8 q=a-b-c; H=((a&15)<(b&15)+c); C=(int)a<(int)b+c; V=((a^b)&(a^q))>>7; N=q>>7; Z=(q==0)&&(kz?Z:1); fS(); return q; }
void lg(u8 q){V=0;N=q>>7;Z=q==0;fS();}
bool two(u16 o){ return (o&0xFC0F)==0x9000||(o&0xFE0E)==0x940C||(o&0xFE0E)==0x940E; }
void skip(){ if(two(fl[pc])){pc+=2;cyc+=2;} else {pc++;cyc++;} }
void step(){
  u16 o=fl[pc++]; cyc++; int d=(o>>4)&31, r=(o&15)|((o>>5)&16); u8 K=(o&15)|((o>>4)&0xF0); int dh=16+((o>>4)&15);
  #define R m
  #define W(x) (m[x]|(m[(x)+1]<<8))
  #define SW(x,v) {u16 _v=(v);m[x]=_v;m[(x)+1]=_v>>8;}
  switch(o>>12){
  case 0: if(o==0) return;
    switch((o>>8)&15){ case 1:{int D=((o>>4)&15)*2,q=(o&15)*2; m[D]=m[q];m[D+1]=m[q+1];return;}
     case 2:{int p=(int8_t)m[dh]*(int8_t)m[16+(o&15)]; SW(0,p);C=(p>>15)&1;Z=(p&0xFFFF)==0;cyc++;return;}
     case 3:{int a=16+((o>>4)&7),b=16+(o&7); int k=((o>>6)&2)|((o>>3)&1); int p;
       if(k==0) p=(int8_t)m[a]*m[b]; else if(k==1) p=m[a]*m[b]; else if(k==2) p=(int8_t)m[a]*(int8_t)m[b]; else p=(int8_t)m[a]*m[b];
       C=(p>>15)&1; if(k) p<<=1; SW(0,p); Z=(p&0xFFFF)==0; cyc++; return;} }
    switch((o>>10)&3){ case 1: sub(m[d],m[r],C,true);return; case 2: m[d]=sub(m[d],m[r],C,true);return; case 3: m[d]=add(m[d],m[r],0);return; } break;
  case 1: switch((o>>10)&3){ case 0: if(m[d]==m[r]) skip(); return; case 1: sub(m[d],m[r],0,false);return; case 2: m[d]=sub(m[d],m[r],0,false);return; case 3: m[d]=add(m[d],m[r],C);return; } break;
  case 2: switch((o>>10)&3){ case 0: m[d]&=m[r];lg(m[d]);return; case 1: m[d]^=m[r];lg(m[d]);return; case 2: m[d]|=m[r];lg(m[d]);return; case 3: m[d]=m[r];return; } break;
  case 3: sub(m[dh],K,0,false);return; case 4: m[dh]=sub(m[dh],K,C,true);return; case 5: m[dh]=sub(m[dh],K,0,false);return;
  case 6: m[dh]|=K;lg(m[dh]);return; case 7: m[dh]&=K;lg(m[dh]);return;
  case 8: case 10: { int q=(o&7)|((o>>7)&0x18)|((o>>8)&0x20); u16 a=W((o&8)?28:30)+q; cyc++; if(o&0x200) wr(a,m[d]); else m[d]=rd(a); return; }
  case 9: {
    int sb=(o>>8)&15;
    if(sb<=1){ cyc++; switch(o&15){ case 0: m[d]=rd(fl[pc++]);return;
      case 1:{u16 a=W(30);m[d]=rd(a);SW(30,a+1);return;} case 2:{u16 a=W(30)-1;SW(30,a);m[d]=rd(a);return;}
      case 4: case 5:{u16 a=W(30);u8 b=fl[a>>1]>>((a&1)*8); if(o&1) SW(30,a+1); m[d]=b;cyc++;return;}
      case 9:{u16 a=W(28);m[d]=rd(a);SW(28,a+1);return;} case 10:{u16 a=W(28)-1;SW(28,a);m[d]=rd(a);return;}
      case 12: m[d]=rd(W(26));return; case 13:{u16 a=W(26);m[d]=rd(a);SW(26,a+1);return;} case 14:{u16 a=W(26)-1;SW(26,a);m[d]=rd(a);return;}
      case 15: m[d]=pop8();return; } break; }
    if(sb<=3){ cyc++; switch(o&15){ case 0: wr(fl[pc++],m[d]);return;
      case 1:{u16 a=W(30);u8 v=m[d];SW(30,a+1);wr(a,v);return;} case 2:{u16 a=W(30)-1;u8 v=m[d];SW(30,a);wr(a,v);return;}
      case 9:{u16 a=W(28);u8 v=m[d];SW(28,a+1);wr(a,v);return;} case 10:{u16 a=W(28)-1;u8 v=m[d];SW(28,a);wr(a,v);return;}
      case 12: wr(W(26),m[d]);return; case 13:{u16 a=W(26);u8 v=m[d];SW(26,a+1);wr(a,v);return;} case 14:{u16 a=W(26)-1;u8 v=m[d];SW(26,a);wr(a,v);return;}
      case 15: push8(m[d]);return; } break; }
    if(sb<=5){
      if(o==0x9508){poppc();cyc+=3;return;} if(o==0x9518){poppc();cyc+=3;I=1;iDelay=1;return;}
      if(o==0x95A8||o==0x9588||o==0x9598) return; if(o==0x95C8){u16 a=W(30);m[0]=fl[a>>1]>>((a&1)*8);cyc+=2;return;}
      if(o==0x9409){pc=W(30);cyc++;return;} if(o==0x9509){pushpc();pc=W(30);cyc+=2;return;}
      if((o&0xFF8F)==0x9408||(o&0xFF8F)==0x9488){ int b=(o>>4)&7; u8 v=(o&0x80)?0:1; u8*fg[8]={&C,&Z,&N,&V,&S,&H,&T,&I}; if(b==7&&v&&!I) iDelay=1; *fg[b]=v; return; }
      if((o&0xFE0E)==0x940C){pc=fl[pc];cyc+=2;return;}
      if((o&0xFE0E)==0x940E){u16 t=fl[pc++];pushpc();pc=t;cyc+=3;return;}
      u8 x=m[d],q; switch(o&15){ case 0:q=~x;C=1;lg(q);m[d]=q;return; case 1:m[d]=sub(0,x,0,false);return; case 2:m[d]=x<<4|x>>4;return;
        case 3:q=x+1;V=x==0x7F;N=q>>7;Z=q==0;fS();m[d]=q;return; case 10:q=x-1;V=x==0x80;N=q>>7;Z=q==0;fS();m[d]=q;return;
        case 5:q=(x>>1)|(x&0x80);goto sh; case 6:q=x>>1;goto sh; case 7:q=(x>>1)|(C<<7); sh: C=x&1;N=q>>7;Z=q==0;V=N^C;fS();m[d]=q;return; } break; }
    if(sb<=7){ int D=24+((o>>4)&3)*2; int k=(o&15)|((o>>2)&0x30); u16 a=W(D),q; cyc++;
      if(sb==6){q=a+k; V=(~a&q)>>15&1; C=(~q&a)>>15&1;} else {q=a-k; V=(a&~q)>>15&1; C=(q&~a)>>15&1;} N=q>>15;Z=q==0;fS();SW(D,q);return; }
    if(sb<=11){ u16 a=0x20+((o>>3)&31); int b=o&7; if(sb==8){cyc++;wr(a,rd(a)&~(1<<b));return;} if(sb==10){cyc++; if(a==0x35||a==0x36) wr(a,1<<b); else wr(a,rd(a)|(1<<b));return;}
      bool s=(rd(a)>>b)&1; if((sb==9&&!s)||(sb==11&&s)) skip(); return; }
    { u16 p=m[d]*m[r]; SW(0,p); C=p>>15; Z=p==0; cyc++; return; } }
  case 11: { u16 a=0x20+((o&15)|((o>>5)&0x30)); if(o&0x800) wr(a,m[d]); else m[d]=rd(a); return; }
  case 12: { int k=o&0xFFF; if(k&0x800)k-=0x1000; pc+=k; cyc++; return; }
  case 13: { int k=o&0xFFF; if(k&0x800)k-=0x1000; pushpc(); pc+=k; cyc+=2; return; }
  case 14: m[dh]=K; return;
  case 15: { if(!(o&0x800)){ u8 fg[8]={C,Z,N,V,S,H,T,I}; bool s=fg[o&7]; int k=(o>>3)&127; if(k&64)k-=128; if(s==!(o&0x400)){pc+=k;cyc++;} return; }
    int b=o&7; switch((o>>9)&3){ case 0: m[d]=(m[d]&~(1<<b))|(T<<b);return; case 1: T=(m[d]>>b)&1;return; case 2: if(!((m[d]>>b)&1)) skip();return; case 3: if((m[d]>>b)&1) skip();return; } } }
  fprintf(stderr,"неизвестная команда %04x @%04x\n",o,(pc-1)*2); exit(2);
}
int main(int ac,char**av){
  memset(fl,0xFF,sizeof fl); FILE*f=fopen(av[1],"r"); char ln[600]; u8*fb=(u8*)fl;
  while(fgets(ln,600,f)){ int n,a,t; sscanf(ln+1,"%2x%4x%2x",&n,&a,&t); if(t==0) for(int i=0;i<n;i++){int b;sscanf(ln+9+2*i,"%2x",&b); fb[a+i]=b;} }
  double secs=atof(av[2]); scen=av[3]; string pre=av[4]; vector<double> snaps;
  for(int i=5;i<ac;i++){ string s=av[i]; size_t p=s.find(':'); if(s.substr(0,p)=="snap") snaps.push_back(atof(s.c_str()+p+1)); else rx.push_back({(u64)(atof(s.c_str())*F),(u8)s[p+1]}); }
  m[0xC0]=0x20; m[0x5D]=0xFF; m[0x5E]=8; u16 minSP=0x8FF; size_t si=0; u64 end=(u64)(secs*F); u64 ledOn=0; vector<pair<double,int>> led; int lastLed=-1; u8 *chk=m;
  (void)chk;(void)ledOn;
  while(cyc<end){ step(); events(); interrupts_(); u16 s=SPv; if(s<minSP&&s>0x100) minSP=s;
    int l=(m[0x25]>>5)&1; if(l!=lastLed){led.push_back({cyc/F,l});lastLed=l;}
    if(si<snaps.size()&&cyc/F>=snaps[si]){ char n[300]; sprintf(n,"%s_%g.pgm",pre.c_str(),snaps[si]); FILE*g=fopen(n,"wb"); fprintf(g,"P5 128 64 255\n"); for(int y=0;y<64;y++)for(int x=0;x<128;x++) fputc((dispOn&&(gram[y/8][x]>>(y&7)&1))?255:0,g); fclose(g); si++; } }
  sort(iv.begin(),iv.end()); size_t n=iv.size();
  printf("шаг опроса A0, мкс: мин %.2f  1%% %.2f  медиана %.2f  99%% %.2f  макс %.2f (%zu)\n",iv[0],iv[n/100],iv[n/2],iv[n-1-n/100],iv[n-1],n);
  u64 a=~0ull,b=0; for(size_t i=3;i+1<perSec.size();i++){a=min(a,perSec[i]);b=max(b,perSec[i]);} printf("отсчётов/с: %llu..%llu; минимальный SP 0x%03X; кадров OLED %llu; неизв. команд OLED %llu\n",(unsigned long long)a,(unsigned long long)b,minSP,(unsigned long long)frames,(unsigned long long)badCmd);
  printf("I2C-операций %llu, из них во время АЦП %llu\n",(unsigned long long)twBytes,(unsigned long long)overlap);
  printf("светодиод:"); for(auto&p:led) printf(" %.1fс=%d",p.first,p.second); puts("");
  FILE*g=fopen((pre+"_serial.txt").c_str(),"wb"); fwrite(ser.data(),1,ser.size(),g); fclose(g);
}
