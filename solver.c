// Two-phase Rubik's Cube solver core (C, compiled to WebAssembly for the entry).
// Algorithm: Herbert Kociemba's two-phase algorithm, coordinates/move tables/pruning
// tables following cubejs 1.3.2 (MIT; see NOTICE in the entry repo), as the make.fun
// house baseline ships it, ported to C with a node-budgeted search that keeps looking
// for shorter solutions. Deterministic: counts nodes, never the clock.
#include <stdint.h>

#ifdef WASM_BUILD
void *memset(void*,int,unsigned long);
void *memcpy(void*,const void*,unsigned long);
void *memmove(void*,const void*,unsigned long);
unsigned long strlen(const char*);
int strcmp(const char*,const char*);
#else
#include <string.h>
#endif
#ifndef WASM_BUILD
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#endif

typedef struct { int8_t cp[8]; uint8_t co[8]; int8_t ep[12]; uint8_t eo[12]; } Cube;

static const int8_t BASIC_CP[6][8] = {
  {3,0,1,2,4,5,6,7},{4,1,2,0,7,5,6,3},{1,5,2,3,0,4,6,7},
  {0,1,2,3,5,6,7,4},{0,2,6,3,4,1,5,7},{0,1,3,7,4,5,2,6}};
static const uint8_t BASIC_CO[6][8] = {
  {0,0,0,0,0,0,0,0},{2,0,0,1,1,0,0,2},{1,2,0,0,2,1,0,0},
  {0,0,0,0,0,0,0,0},{0,1,2,0,0,2,1,0},{0,0,1,2,0,0,2,1}};
static const int8_t BASIC_EP[6][12] = {
  {3,0,1,2,4,5,6,7,8,9,10,11},{8,1,2,3,11,5,6,7,4,9,10,0},
  {0,9,2,3,4,8,6,7,1,5,10,11},{0,1,2,3,5,6,7,4,8,9,10,11},
  {0,1,10,3,4,5,9,7,8,2,6,11},{0,1,2,11,4,5,6,10,8,9,3,7}};
static const uint8_t BASIC_EO[6][12] = {
  {0,0,0,0,0,0,0,0,0,0,0,0},{0,0,0,0,0,0,0,0,0,0,0,0},
  {0,1,0,0,0,1,0,0,1,1,0,0},{0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0},{0,0,0,1,0,0,0,1,0,0,1,1}};

static void cube_init(Cube *c){
  for(int i=0;i<8;i++){c->cp[i]=i;c->co[i]=0;}
  for(int i=0;i<12;i++){c->ep[i]=i;c->eo[i]=0;}
}
static void corner_mul(Cube *c,int face){
  int8_t cp[8]; uint8_t co[8];
  for(int to=0;to<8;to++){int from=BASIC_CP[face][to];cp[to]=c->cp[from];co[to]=(c->co[from]+BASIC_CO[face][to])%3;}
  memcpy(c->cp,cp,8);memcpy(c->co,co,8);
}
static void edge_mul(Cube *c,int face){
  int8_t ep[12]; uint8_t eo[12];
  for(int to=0;to<12;to++){int from=BASIC_EP[face][to];ep[to]=c->ep[from];eo[to]=(c->eo[from]+BASIC_EO[face][to])&1;}
  memcpy(c->ep,ep,12);memcpy(c->eo,eo,12);
}
static void cube_turn(Cube *c,int m){
  int face=m/3;
  for(int k=0;k<=m%3;k++){corner_mul(c,face);edge_mul(c,face);}
}
static int cube_solved(const Cube *c){
  for(int i=0;i<8;i++) if(c->cp[i]!=i||c->co[i]) return 0;
  for(int i=0;i<12;i++) if(c->ep[i]!=i||c->eo[i]) return 0;
  return 1;
}

// ---- facelets ----
static const char FACES[7]="URFDLB";
#define FF(face,n) (9*(face)+(n)-1)
// faces U0 R1 F2 D3 L4 B5
static const uint8_t CORNER_FACELET[8][3]={
 {FF(0,9),FF(1,1),FF(2,3)},{FF(0,7),FF(2,1),FF(4,3)},{FF(0,1),FF(4,1),FF(5,3)},{FF(0,3),FF(5,1),FF(1,3)},
 {FF(3,3),FF(2,9),FF(1,7)},{FF(3,1),FF(4,9),FF(2,7)},{FF(3,7),FF(5,9),FF(4,7)},{FF(3,9),FF(1,9),FF(5,7)}};
static const uint8_t EDGE_FACELET[12][2]={
 {FF(0,6),FF(1,2)},{FF(0,8),FF(2,2)},{FF(0,4),FF(4,2)},{FF(0,2),FF(5,2)},
 {FF(3,6),FF(1,8)},{FF(3,2),FF(2,8)},{FF(3,4),FF(4,8)},{FF(3,8),FF(5,8)},
 {FF(2,6),FF(1,4)},{FF(2,4),FF(4,6)},{FF(5,6),FF(4,4)},{FF(5,4),FF(1,6)}};
static const char CORNER_COLOR[8][4]={"URF","UFL","ULB","UBR","DFR","DLF","DBL","DRB"};
static const char EDGE_COLOR[12][3]={"UR","UF","UL","UB","DR","DF","DL","DB","FR","FL","BL","BR"};

static void to_facelets(const Cube *c,char *out){
  for(int i=0;i<6;i++) out[9*i+4]=FACES[i];
  for(int i=0;i<8;i++) for(int n=0;n<3;n++) out[CORNER_FACELET[i][(n+c->co[i])%3]]=CORNER_COLOR[c->cp[i]][n];
  for(int i=0;i<12;i++) for(int n=0;n<2;n++) out[EDGE_FACELET[i][(n+c->eo[i])&1]]=EDGE_COLOR[c->ep[i]][n];
  out[54]=0;
}
static int from_facelets(const char *s,Cube *c){
  if(strlen(s)!=54) return 0;
  for(int i=0;i<6;i++) if(s[9*i+4]!=FACES[i]) return 0;
  cube_init(c);
  int seenC[8]={0},seenE[12]={0};
  for(int i=0;i<8;i++){
    int ori=0;
    while(ori<3 && s[CORNER_FACELET[i][ori]]!='U' && s[CORNER_FACELET[i][ori]]!='D') ori++;
    if(ori==3) return 0;
    char c0=s[CORNER_FACELET[i][ori]],c1=s[CORNER_FACELET[i][(ori+1)%3]],c2=s[CORNER_FACELET[i][(ori+2)%3]];
    int j=-1;
    for(int k=0;k<8;k++) if(CORNER_COLOR[k][0]==c0&&CORNER_COLOR[k][1]==c1&&CORNER_COLOR[k][2]==c2) j=k;
    if(j<0||seenC[j]) return 0;
    seenC[j]=1;c->cp[i]=j;c->co[i]=ori;
  }
  for(int i=0;i<12;i++){
    char a=s[EDGE_FACELET[i][0]],b=s[EDGE_FACELET[i][1]];
    int j=-1,o=0;
    for(int k=0;k<12;k++) if(EDGE_COLOR[k][0]==a&&EDGE_COLOR[k][1]==b) j=k;
    if(j<0){for(int k=0;k<12;k++) if(EDGE_COLOR[k][0]==b&&EDGE_COLOR[k][1]==a) j=k;o=1;}
    if(j<0||seenE[j]) return 0;
    seenE[j]=1;c->ep[i]=j;c->eo[i]=o;
  }
  char back[55];to_facelets(c,back);
  return strcmp(back,s)==0;
}

// ---- coordinates ----
static int Cnk(int n,int k){
  if(n<k) return 0;
  if(k>n/2) k=n-k;
  int s=1;
  for(int i=n,j=1;i!=n-k;i--,j++){s*=i;s/=j;}
  return s;
}
static int factorial(int n){int r=1;for(int i=2;i<=n;i++)r*=i;return r;}
static void rotL(int *a,int l,int r){int t=a[l];for(int i=l;i<r;i++)a[i]=a[i+1];a[r]=t;}
static void rotR(int *a,int l,int r){int t=a[r];for(int i=r;i>l;i--)a[i]=a[i-1];a[l]=t;}

// permutationIndex(corners,start,end,fromEnd)
static void perm_set(Cube *cube,int corners,int start,int end,int fromEnd,int index){
  int maxOur=end-start, maxB=factorial(maxOur+1), maxAll=corners?7:11;
  int our[12];
  for(int i=0;i<=maxOur;i++) our[i]=i+start;
  int b=index%maxB, a=index/maxB;
  int8_t *perm=corners?cube->cp:cube->ep;
  for(int i=0;i<=maxAll;i++) perm[i]=-1;
  for(int j=1;j<=maxOur;j++){
    int k=b%(j+1); b/=(j+1);
    while(k>0){rotR(our,0,j);k--;}
  }
  int x=maxOur;
  if(fromEnd){
    for(int j=0;j<=maxAll;j++){
      int cc=Cnk(maxAll-j,x+1);
      if(a-cc>=0){perm[j]=our[maxOur-x];a-=cc;x--;}
    }
  }else{
    for(int j=maxAll;j>=0;j--){
      int cc=Cnk(j,x+1);
      if(a-cc>=0){perm[j]=our[x];a-=cc;x--;}
    }
  }
}
static int perm_get(const Cube *cube,int corners,int start,int end,int fromEnd){
  int maxOur=end-start, maxB=factorial(maxOur+1), maxAll=corners?7:11;
  int our[12];
  for(int i=0;i<=maxOur;i++) our[i]=-1;
  const int8_t *perm=corners?cube->cp:cube->ep;
  int a=0,b=0,x=0;
  if(fromEnd){
    for(int j=maxAll;j>=0;j--) if(start<=perm[j]&&perm[j]<=end){a+=Cnk(maxAll-j,x+1);our[maxOur-x]=perm[j];x++;}
  }else{
    for(int j=0;j<=maxAll;j++) if(start<=perm[j]&&perm[j]<=end){a+=Cnk(j,x+1);our[x]=perm[j];x++;}
  }
  for(int j=maxOur;j>=0;j--){
    int k=0;
    while(our[j]!=start+j){rotL(our,0,j);k++;}
    b=(j+1)*b+k;
  }
  return a*maxB+b;
}

enum {CO_TWIST,CO_FLIP,CO_URFtoDLF,CO_URtoUL,CO_UBtoDF,CO_URtoDF,CO_FRtoBR};
static void coord_set(Cube *cube,int coord,int v){
  switch(coord){
    case CO_TWIST:{int par=0;for(int i=6;i>=0;i--){int o=v%3;v/=3;cube->co[i]=o;par+=o;}cube->co[7]=(3-(par%3))%3;break;}
    case CO_FLIP:{int par=0;for(int i=10;i>=0;i--){int o=v&1;v>>=1;cube->eo[i]=o;par+=o;}cube->eo[11]=(2-(par&1))&1;break;}
    case CO_URFtoDLF: perm_set(cube,1,0,5,0,v);break;
    case CO_URtoUL: perm_set(cube,0,0,2,0,v);break;
    case CO_UBtoDF: perm_set(cube,0,3,5,0,v);break;
    case CO_URtoDF: perm_set(cube,0,0,5,0,v);break;
    case CO_FRtoBR: perm_set(cube,0,8,11,1,v);break;
  }
}
static int coord_get(const Cube *cube,int coord){
  switch(coord){
    case CO_TWIST:{int v=0;for(int i=0;i<=6;i++)v=3*v+cube->co[i];return v;}
    case CO_FLIP:{int v=0;for(int i=0;i<=10;i++)v=2*v+cube->eo[i];return v;}
    case CO_URFtoDLF: return perm_get(cube,1,0,5,0);
    case CO_URtoUL: return perm_get(cube,0,0,2,0);
    case CO_UBtoDF: return perm_get(cube,0,3,5,0);
    case CO_URtoDF: return perm_get(cube,0,0,5,0);
    case CO_FRtoBR: return perm_get(cube,0,8,11,1);
  }
  return 0;
}
static int corner_parity(const Cube *cube){
  int s=0;
  for(int i=7;i>=1;i--) for(int j=i-1;j>=0;j--) if(cube->cp[j]>cube->cp[i]) s++;
  return s&1;
}

// ---- tables ----
#define N_TWIST 2187
#define N_FLIP 2048
#define N_FRtoBR 11880
#define N_SLICE1 495
#define N_SLICE2 24
#define N_URFtoDLF 20160
#define N_URtoDF 20160
#define N_URtoUL 1320
#define N_UBtoDF 1320

static uint16_t T_twist[N_TWIST*18], T_flip[N_FLIP*18], T_FRtoBR[N_FRtoBR*18];
static uint16_t T_URFtoDLF[N_URFtoDLF*18], T_URtoDF[N_URtoDF*18];
static uint16_t T_URtoUL[N_URtoUL*18], T_UBtoDF[N_UBtoDF*18];
static int16_t T_merge[336*336];
static uint8_t T_sliceTwist[N_SLICE1*N_TWIST], T_sliceFlip[N_SLICE1*N_FLIP];
static uint8_t T_twistFlip[N_TWIST*N_FLIP];
static uint8_t T_sliceURF[N_SLICE2*N_URFtoDLF*2], T_sliceUR[N_SLICE2*N_URtoDF*2];
static int tables_ready=0;

static const uint8_t PARITY_MOVE[2][18]={
 {1,0,1,1,0,1,1,0,1,1,0,1,1,0,1,1,0,1},
 {0,1,0,0,1,0,0,1,0,0,1,0,0,1,0,0,1,0}};
static const uint8_t MOVES2[10]={0,1,2,4,7,9,10,11,13,16};
static uint8_t IN_MOVES2[18];
static int8_t NEXT1[7][18]; static int NEXT1_LEN[7];
static int8_t NEXT2[7][10]; static int NEXT2_LEN[7];

static void move_table(int corners,int coord,int size,uint16_t *table){
  Cube cube; cube_init(&cube);
  for(int i=0;i<size;i++){
    coord_set(&cube,coord,i);
    for(int j=0;j<6;j++){
      for(int k=0;k<3;k++){
        if(corners) corner_mul(&cube,j); else edge_mul(&cube,j);
        table[i*18+j*3+k]=coord_get(&cube,coord);
      }
      if(corners) corner_mul(&cube,j); else edge_mul(&cube,j);
    }
  }
}

// BFS pruning table; next(i,m) via kind
static int prune_next(int kind,int i,int m){
  if(kind==0){int slice=i%N_SLICE1,twist=i/N_SLICE1;return T_twist[twist*18+m]*N_SLICE1+(T_FRtoBR[slice*24*18+m]/24);}
  if(kind==1){int slice=i%N_SLICE1,flip=i/N_SLICE1;return T_flip[flip*18+m]*N_SLICE1+(T_FRtoBR[slice*24*18+m]/24);}
  if(kind==2){int par=i&1,slice=(i/2)%N_SLICE2,c=i/2/N_SLICE2;return (T_URFtoDLF[c*18+m]*N_SLICE2+T_FRtoBR[slice*18+m])*2+PARITY_MOVE[par][m];}
  if(kind==3){int par=i&1,slice=(i/2)%N_SLICE2,c=i/2/N_SLICE2;return (T_URtoDF[c*18+m]*N_SLICE2+T_FRtoBR[slice*18+m])*2+PARITY_MOVE[par][m];}
  if(kind==4){int flip=i%N_FLIP,twist=i/N_FLIP;return T_twist[twist*18+m]*N_FLIP+T_flip[flip*18+m];}
  if(kind==5){int fr=i%N_FRtoBR,flip=i/N_FRtoBR;return T_flip[flip*18+m]*N_FRtoBR+T_FRtoBR[fr*18+m];}
  /*kind6*/{int fr=i%N_FRtoBR,twist=i/N_FRtoBR;return T_twist[twist*18+m]*N_FRtoBR+T_FRtoBR[fr*18+m];}
}
static int prune_queue[4500000];
static void pruning_table(uint8_t *table,int size,int kind,int phase2){
  memset(table,255,size);
  int head=0,tail=0;
  int ngoal=(kind==5||kind==6)?24:1;
  for(int i=0;i<ngoal;i++){table[i]=0;prune_queue[tail++]=i;}
  while(head<tail){
    int i=prune_queue[head++];
    int d=table[i]+1;
    if(phase2){
      for(int k=0;k<10;k++){int j=prune_next(kind,i,MOVES2[k]);if(table[j]==255){table[j]=d;prune_queue[tail++]=j;}}
    }else{
      for(int m=0;m<18;m++){int j=prune_next(kind,i,m);if(table[j]==255){table[j]=d;prune_queue[tail++]=j;}}
    }
  }
}

static void build_next(void){
  for(int k=0;k<10;k++) IN_MOVES2[MOVES2[k]]=1;
  for(int last=0;last<7;last++){
    int n=0;
    for(int face=0;face<6;face++) if(last==6||(face!=last&&face!=last-3)) for(int p=0;p<3;p++) NEXT1[last][n++]=face*3+p;
    NEXT1_LEN[last]=n;
    n=0;
    for(int k=0;k<10;k++){int m=MOVES2[k],f=m/3;if(last==6||(f!=last&&f!=last-3)) NEXT2[last][n++]=m;}
    NEXT2_LEN[last]=n;
  }
}
static uint64_t rng_state;
static uint64_t rng_next(void){uint64_t z=(rng_state+=0x9e3779b97f4a7c15ULL);z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);}
void shuffle_next(uint64_t seed){
  build_next();
  rng_state=seed;
  for(int last=0;last<7;last++){
    for(int i=NEXT1_LEN[last]-1;i>0;i--){int j=rng_next()%(i+1);int8_t t=NEXT1[last][i];NEXT1[last][i]=NEXT1[last][j];NEXT1[last][j]=t;}
    for(int i=NEXT2_LEN[last]-1;i>0;i--){int j=rng_next()%(i+1);int8_t t=NEXT2[last][i];NEXT2[last][i]=NEXT2[last][j];NEXT2[last][j]=t;}
  }
}
void restore_next(void){build_next();}
void init_tables(void){
  if(tables_ready) return;
  build_next();
  move_table(1,CO_TWIST,N_TWIST,T_twist);
  move_table(0,CO_FLIP,N_FLIP,T_flip);
  move_table(0,CO_FRtoBR,N_FRtoBR,T_FRtoBR);
  move_table(1,CO_URFtoDLF,N_URFtoDLF,T_URFtoDLF);
  move_table(0,CO_URtoDF,N_URtoDF,T_URtoDF);
  move_table(0,CO_URtoUL,N_URtoUL,T_URtoUL);
  move_table(0,CO_UBtoDF,N_UBtoDF,T_UBtoDF);
  {
    Cube a,b;cube_init(&a);cube_init(&b);
    for(int x=0;x<336;x++) for(int y=0;y<336;y++){
      coord_set(&a,CO_URtoUL,x);
      coord_set(&b,CO_UBtoDF,y);
      int v=0;
      for(int i=0;i<8;i++) if(a.ep[i]!=-1){
        if(b.ep[i]!=-1){v=-1;break;}
        b.ep[i]=a.ep[i];
      }
      T_merge[x*336+y]=(v==-1)?-1:(int16_t)coord_get(&b,CO_URtoDF);
    }
  }
  pruning_table(T_twistFlip,N_TWIST*N_FLIP,4,0);
  pruning_table(T_sliceTwist,N_SLICE1*N_TWIST,0,0);
  pruning_table(T_sliceFlip,N_SLICE1*N_FLIP,1,0);
  pruning_table(T_sliceURF,N_SLICE2*N_URFtoDLF*2,2,1);
  pruning_table(T_sliceUR,N_SLICE2*N_URtoDF*2,3,1);
  tables_ready=1;
}

// ---- search ----
static int8_t path_[64], best_[64];
static int best_len, first_only, stop_;
static long long spent_, node_budget;
long long stat_p1_nodes,stat_p2_nodes,stat_probes,stat_p2_calls;
int d1_offset=0;
int stat_best_d1[64];
long long stat_sum[32],stat_d1[32];
static int flip0,twist0,frtobr0,slice0,parity0,urftodlf0,urtoul0,ubtodf0;

static inline int dist1(int flip,int twist,int frtobr){
  int slice=frtobr/24;
  int a=T_sliceFlip[N_SLICE1*flip+slice];
  int b=T_sliceTwist[N_SLICE1*twist+slice];
  int c=T_twistFlip[twist*N_FLIP+flip];
  int m=a>b?a:b;
  if(c>m)m=c;
  return m;
}
static inline int dist2(int urtodf,int urftodlf,int frtobr,int parity){
  int a=T_sliceUR[(N_SLICE2*urtodf+frtobr)*2+parity];
  int b=T_sliceURF[(N_SLICE2*urftodlf+frtobr)*2+parity];
  return a>b?a:b;
}

static int phase2(int depth,int togo,int urtodf,int urftodlf,int frtobr,int parity,int last){
  stat_p2_nodes++;
  if(++spent_>node_budget){stop_=1;return 0;}
  int d=dist2(urtodf,urftodlf,frtobr,parity);
  if(togo==0) return d==0;
  if(d>togo) return 0;
  const int8_t *next=NEXT2[last];
  int n=NEXT2_LEN[last];
  for(int k=0;k<n;k++){
    int m=next[k];
    path_[depth]=m;
    if(phase2(depth+1,togo-1,T_URtoDF[urtodf*18+m],T_URFtoDLF[urftodlf*18+m],T_FRtoBR[frtobr*18+m],PARITY_MOVE[parity][m],m/3)) return 1;
    if(stop_) return 0;
  }
  return 0;
}

static void start_phase2(int d1){
  stat_probes++;
  int urftodlf=urftodlf0,frtobr=frtobr0,parity=parity0,urtoul=urtoul0,ubtodf=ubtodf0;
  for(int i=0;i<d1;i++){
    int m=path_[i];
    urftodlf=T_URFtoDLF[urftodlf*18+m];
    frtobr=T_FRtoBR[frtobr*18+m];
    parity=PARITY_MOVE[parity][m];
    urtoul=T_URtoUL[urtoul*18+m];
    ubtodf=T_UBtoDF[ubtodf*18+m];
  }
  int urtodf=T_merge[urtoul*336+ubtodf];
  if(urtodf<0) return;
  int last=d1==0?6:path_[d1-1]/3;
  int d2min=dist2(urtodf,urftodlf,frtobr,parity);
  for(int d2=d2min;d1+d2<best_len;d2++){
    stat_p2_calls++;
    if(phase2(d1,d2,urtodf,urftodlf,frtobr,parity,last)){
      memcpy(best_,path_,d1+d2);
      best_len=d1+d2;
      if(first_only) stop_=1;
      return;
    }
    if(stop_) return;
  }
}

static void phase1(int depth,int togo,int flip,int twist,int frtobr,int last){
  stat_p1_nodes++;
  if(++spent_>node_budget){stop_=1;return;}
  int d=dist1(flip,twist,frtobr);
  if(togo==0){
    if(d==0&&(depth==0||!IN_MOVES2[(uint8_t)path_[depth-1]])) start_phase2(depth);
    return;
  }
  if(d>togo) return;
  const int8_t *next=NEXT1[last];
  int n=NEXT1_LEN[last];
  for(int k=0;k<n;k++){
    int m=next[k];
    path_[depth]=m;
    phase1(depth+1,togo-1,T_flip[flip*18+m],T_twist[twist*18+m],T_FRtoBR[frtobr*18+m],m/3);
    if(stop_) return;
  }
}

// Solve cube; only solutions with length < limit are accepted (limit = maxLength+1
// for a fresh search, or current best length to search strictly for an improvement).
// Returns length found (0 = none) and writes moves to out. *nodes_out = nodes spent.
int solve_cube(const Cube *cube,int limit,long long nodes,int first,int8_t *out,long long *nodes_out){
  init_tables();
  flip0=coord_get(cube,CO_FLIP);
  twist0=coord_get(cube,CO_TWIST);
  frtobr0=coord_get(cube,CO_FRtoBR);
  slice0=frtobr0/24;
  parity0=corner_parity(cube);
  urftodlf0=coord_get(cube,CO_URFtoDLF);
  urtoul0=coord_get(cube,CO_URtoUL);
  ubtodf0=coord_get(cube,CO_UBtoDF);
  best_len=limit;
  stat_p1_nodes=stat_p2_nodes=stat_probes=stat_p2_calls=0;
  first_only=first;
  node_budget=nodes;
  spent_=0;stop_=0;
  int d1start=dist1(flip0,twist0,frtobr0);
  if(d1_offset==0){
    for(int d1=d1start;d1<best_len&&!stop_;d1++)
      phase1(0,d1,flip0,twist0,frtobr0,6);
  }else{
    int start=d1start+d1_offset;
    for(int d1=start;d1<best_len&&!stop_;d1++)
      phase1(0,d1,flip0,twist0,frtobr0,6);
    for(int d1=start-1;d1>=d1start&&!stop_;d1--)
      phase1(0,d1,flip0,twist0,frtobr0,6);
  }
  if(nodes_out) *nodes_out=spent_<node_budget?spent_:node_budget;
  if(best_len<limit){memcpy(out,best_,best_len);return best_len;}
  return 0;
}


// ---- stochastic greedy phase1 rollouts ----
static uint64_t roll_rng;
static uint64_t roll_next(void){uint64_t z=(roll_rng+=0x9e3779b97f4a7c15ULL);z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);}
// params: temp_milli = noise scale x1000 added to dist1 score; max_d1
int rollout_search(const Cube *cube,int limit,int rollouts,uint64_t seed,int temp_milli,int max_d1,int8_t *out,long long *nodes_out){
  init_tables();
  flip0=coord_get(cube,CO_FLIP);
  twist0=coord_get(cube,CO_TWIST);
  frtobr0=coord_get(cube,CO_FRtoBR);
  slice0=frtobr0/24;
  parity0=corner_parity(cube);
  urftodlf0=coord_get(cube,CO_URFtoDLF);
  urtoul0=coord_get(cube,CO_URtoUL);
  ubtodf0=coord_get(cube,CO_UBtoDF);
  best_len=limit;
  first_only=0;
  node_budget=4000000000LL;
  spent_=0;stop_=0;
  stat_p1_nodes=stat_p2_nodes=stat_probes=stat_p2_calls=0;
  memset(stat_sum,0,sizeof stat_sum);memset(stat_d1,0,sizeof stat_d1);
  roll_rng=seed;
  for(int r=0;r<rollouts;r++){
    int flip=flip0,twist=twist0,frtobr=frtobr0,last=6;
    int d=dist1(flip,twist,frtobr);
    int depth=0;
    while(d>0&&depth<max_d1){
      const int8_t *next=NEXT1[last];
      int n=NEXT1_LEN[last];
      int best_m=-1; long long best_score=0;
      for(int k=0;k<n;k++){
        int m=next[k];
        int nf=T_flip[flip*18+m],nt=T_twist[twist*18+m],nfr=T_FRtoBR[frtobr*18+m];
        int nd=dist1(nf,nt,nfr);
        // score: dist1 primary, plus noise; penalize increasing dist heavily via nd itself
        long long score=(long long)nd*1000 + (temp_milli? (long long)(roll_next()%(temp_milli+1)) : 0);
        if(best_m<0||score<best_score){best_score=score;best_m=m;}
      }
      int m=best_m;
      path_[depth++]=m;
      flip=T_flip[flip*18+m];twist=T_twist[twist*18+m];frtobr=T_FRtoBR[frtobr*18+m];
      last=m/3;
      d=dist1(flip,twist,frtobr);
      stat_p1_nodes++;
    }
    if(d==0){
      // compute d2min for stats
      int urftodlf=urftodlf0,fr=frtobr0,parity=parity0,urtoul=urtoul0,ubtodf=ubtodf0;
      for(int i=0;i<depth;i++){int m=path_[i];urftodlf=T_URFtoDLF[urftodlf*18+m];fr=T_FRtoBR[fr*18+m];parity=PARITY_MOVE[parity][m];urtoul=T_URtoUL[urtoul*18+m];ubtodf=T_UBtoDF[ubtodf*18+m];}
      int urtodf=T_merge[urtoul*336+ubtodf];
      int d2min=(urtodf<0?99:dist2(urtodf,urftodlf,fr,parity));
      int sum=depth+d2min;
      if(sum>=0&&sum<32) stat_sum[sum]++;
      if(depth<32) stat_d1[depth]++;
    }
    if(d==0&&depth<best_len){
      start_phase2(depth);
      if(stop_) break;
    }
  }
  if(nodes_out) *nodes_out=stat_p1_nodes+stat_p2_nodes;
  if(best_len<limit){memcpy(out,best_,best_len);return best_len;}
  return 0;
}

#ifdef WASM_BUILD
void *memset(void *dst,int v,unsigned long n){unsigned char *d=dst;for(unsigned long i=0;i<n;i++)d[i]=v;return dst;}
void *memcpy(void *dst,const void *src,unsigned long n){unsigned char *d=dst;const unsigned char *s=src;for(unsigned long i=0;i<n;i++)d[i]=s[i];return dst;}
void *memmove(void *dst,const void *src,unsigned long n){unsigned char *d=dst;const unsigned char *s=src;if(d<s){for(unsigned long i=0;i<n;i++)d[i]=s[i];}else{for(unsigned long i=n;i>0;i--)d[i-1]=s[i-1];}return dst;}
unsigned long strlen(const char *s){unsigned long n=0;while(s[n])n++;return n;}
int strcmp(const char *a,const char *b){while(*a&&*a==*b){a++;b++;}return (unsigned char)*a-(unsigned char)*b;}
static uint8_t io_buffer[128];
uint8_t *get_buffer(void){return io_buffer;}
// buffer in: cp[0..7] co[8..15] ep[16..27] eo[28..39]; out moves at 64.., spent i32 at 96
void shuffle_seed(uint32_t seed){shuffle_next(0x9e3779b97f4a7c15ULL ^ ((uint64_t)seed*0xbf58476d1ce4e5b9ULL));}
void restore_order(void){restore_next();}
int solve_buffer(int limit,int nodes,int first){
  Cube cube;
  for(int i=0;i<8;i++){cube.cp[i]=io_buffer[i];cube.co[i]=io_buffer[8+i];}
  for(int i=0;i<12;i++){cube.ep[i]=io_buffer[16+i];cube.eo[i]=io_buffer[28+i];}
  int8_t moves[64];long long spent=0;
  int len=solve_cube(&cube,limit,nodes,first,moves,&spent);
  for(int i=0;i<len;i++) io_buffer[64+i]=moves[i];
  *(int32_t*)(io_buffer+96)=(int32_t)spent;
  return len;
}
#endif
#ifndef WASM_BUILD
// ---- native test driver: rotations + inverse, like the JS entry driver ----
static void geom(int face,int r,int c,int p[3],int n[3]){
  switch(face){
    case 0:p[0]=c-1;p[1]=1;p[2]=r-1;n[0]=0;n[1]=1;n[2]=0;break;      // U
    case 1:p[0]=1;p[1]=1-r;p[2]=1-c;n[0]=1;n[1]=0;n[2]=0;break;      // R
    case 2:p[0]=c-1;p[1]=1-r;p[2]=1;n[0]=0;n[1]=0;n[2]=1;break;      // F
    case 3:p[0]=c-1;p[1]=-1;p[2]=1-r;n[0]=0;n[1]=-1;n[2]=0;break;    // D
    case 4:p[0]=-1;p[1]=1-r;p[2]=c-1;n[0]=-1;n[1]=0;n[2]=0;break;    // L
    default:p[0]=1-c;p[1]=1-r;p[2]=-1;n[0]=0;n[1]=0;n[2]=-1;break;   // B
  }
}
static int face_of_normal(const int n[3]){
  if(n[0]==1)return 1; if(n[0]==-1)return 4;
  if(n[1]==1)return 0; if(n[1]==-1)return 3;
  if(n[2]==1)return 2; return 5;
}
static void mat_vec(const int M[3][3],const int v[3],int out[3]){
  for(int i=0;i<3;i++) out[i]=M[i][0]*v[0]+M[i][1]*v[1]+M[i][2]*v[2];
}
static const int ROT[3][3][3]={
  {{1,0,0},{0,1,0},{0,0,1}},
  {{1,0,0},{0,0,-1},{0,1,0}},
  {{0,-1,0},{1,0,0},{0,0,1}}};
static const int ROT_INV[3][3][3]={
  {{1,0,0},{0,1,0},{0,0,1}},
  {{1,0,0},{0,0,1},{0,-1,0}},
  {{0,1,0},{-1,0,0},{0,0,1}}};

// rotate facelets by ROT[ri]; relabel[oldface]=newface
static void rotate_facelets(const char *s,int ri,char *out,int relabel[6]){
  // index by (p,n)
  static int byPN[3][3][3][3][3][3];
  static int init=0;
  if(!init){
    for(int i=0;i<54;i++){int p[3],n[3];geom(i/9,(i%9)/3,i%3,p,n);byPN[p[0]+1][p[1]+1][p[2]+1][n[0]+1][n[1]+1][n[2]+1]=i;}
    init=1;
  }
  for(int f=0;f<6;f++){int p[3],n[3],mn[3];geom(f,1,1,p,n);mat_vec(ROT[ri],n,mn);relabel[f]=face_of_normal(mn);}
  for(int j=0;j<54;j++){
    int p[3],n[3],sp[3],sn[3];
    geom(j/9,(j%9)/3,j%3,p,n);
    mat_vec(ROT_INV[ri],p,sp);mat_vec(ROT_INV[ri],n,sn);
    int src=byPN[sp[0]+1][sp[1]+1][sp[2]+1][sn[0]+1][sn[1]+1][sn[2]+1];
    int oldface=-1;
    for(int f=0;f<6;f++) if(FACES[f]==s[src]) oldface=f;
    out[j]=FACES[relabel[oldface]];
  }
  out[54]=0;
}
static void inverse_cube(const Cube *c,Cube *inv){
  cube_init(inv);
  for(int i=0;i<8;i++){inv->cp[c->cp[i]]=i;inv->co[c->cp[i]]=(3-c->co[i])%3;}
  for(int i=0;i<12;i++){inv->ep[c->ep[i]]=i;inv->eo[c->ep[i]]=c->eo[i];}
}


// generalized signed-permutation transform (det +1 rotation, -1 reflection)
static int transform_facelets(const char *s,const int M[3][3],char *out,int relabel[6]){
  static int byPN[3][3][3][3][3][3];
  static int init=0;
  if(!init){
    for(int i=0;i<54;i++){int p[3],n[3];geom(i/9,(i%9)/3,i%3,p,n);byPN[p[0]+1][p[1]+1][p[2]+1][n[0]+1][n[1]+1][n[2]+1]=i;}
    init=1;
  }
  int Minv[3][3];
  for(int i=0;i<3;i++)for(int j=0;j<3;j++)Minv[i][j]=M[j][i];
  for(int f=0;f<6;f++){int p[3],n[3],mn[3];geom(f,1,1,p,n);mat_vec(M,n,mn);relabel[f]=face_of_normal(mn);}
  for(int j=0;j<54;j++){
    int p[3],n[3],sp[3],sn[3];
    geom(j/9,(j%9)/3,j%3,p,n);
    mat_vec(Minv,p,sp);mat_vec(Minv,n,sn);
    int src=byPN[sp[0]+1][sp[1]+1][sp[2]+1][sn[0]+1][sn[1]+1][sn[2]+1];
    int oldface=-1;
    for(int f=0;f<6;f++) if(FACES[f]==s[src]) oldface=f;
    out[j]=FACES[relabel[oldface]];
  }
  out[54]=0;
  int det=M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1])-M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0])+M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);
  return det;
}
static int simplify_moves(int8_t *mv,int len){
  int changed=1;
  while(changed){
    changed=0;
    for(int i=0;i+1<len;i++){
      if(mv[i]/3==mv[i+1]/3){
        int p=((mv[i]%3)+1+(mv[i+1]%3)+1)%4;
        if(p==0){memmove(mv+i,mv+i+2,len-i-2);len-=2;}
        else{mv[i]=(mv[i]/3)*3+(p-1);memmove(mv+i+1,mv+i+2,len-i-2);len-=1;}
        changed=1;break;
      }
    }
  }
  return len;
}

static Cube g_orig;
static int g_bestlen;
static int8_t g_bestmoves[64];
static long long g_total_nodes;
static int consider(const int8_t *conv_in,int len){
  int8_t conv[64];memcpy(conv,conv_in,len);
  len=simplify_moves(conv,len);
  Cube check=g_orig;
  for(int i=0;i<len;i++) cube_turn(&check,conv[i]);
  if(!cube_solved(&check)) return -1;
  if(len<g_bestlen){g_bestlen=len;memcpy(g_bestmoves,conv,len);}
  return len;
}
// one search on a transformed/inverted view of facelets; prefix moves (original frame) prepended
static int search_view(const char *facelets,const int M[3][3],int inv,long long nodes,const int8_t *prefix,int prefix_len){
  char rot[55];int relabel[6];
  int det=transform_facelets(facelets,M,rot,relabel);
  Cube cube;
  if(!from_facelets(rot,&cube)) return -2;
  int inv_relabel[6];
  for(int k=0;k<6;k++) inv_relabel[relabel[k]]=k;
  Cube target;
  if(inv) inverse_cube(&cube,&target); else target=cube;
  int8_t moves[64];long long spent=0;
  int limit=g_bestlen-prefix_len;
  if(limit<=0) return 0;
  int len=solve_cube(&target,limit,nodes,0,moves,&spent);
  g_total_nodes+=spent;
  if(getenv("STATS")) printf("  search limit=%d len=%d spent=%lld p1=%lld p2=%lld probes=%lld p2calls=%lld\n",limit,len,spent,stat_p1_nodes,stat_p2_nodes,stat_probes,stat_p2_calls);
  if(len<=0) return 0;
  int8_t conv[64];
  for(int i=0;i<prefix_len;i++) conv[i]=prefix[i];
  for(int i=0;i<len;i++){
    int m=inv?moves[len-1-i]:moves[i];
    int face=m/3,p=m%3;
    if(inv) p=(p==0?2:p==2?0:1);
    if(det<0) p=(p==0?2:p==2?0:1);
    conv[prefix_len+i]=inv_relabel[face]*3+p;
  }
  return consider(conv,prefix_len+len);
}

int main(int argc,char **argv){
  // usage: solver <dir> <nodes_per_search> [max_cubes] [mode] [param]
  // mode0: 3rot x inv; mode1: transforms param=24|48 x inv; mode2: shuffled restarts param=restarts (6 views cycle)
  // mode3: premoves param=depth(1|2); mode4: shuffled restarts param=restarts, 48 transforms cycle
  const char *dir=argc>1?argv[1]:"practice/input";
  long long nodes=argc>2?atoll(argv[2]):3333333;
  int maxcubes=argc>3?atoi(argv[3]):10;
  int mode=argc>4?atoi(argv[4]):0;
  int param=argc>5?atoi(argv[5]):0;
  struct timespec t0,t1;
  clock_gettime(CLOCK_MONOTONIC,&t0);
  init_tables();
  clock_gettime(CLOCK_MONOTONIC,&t1);
  printf("init %.3fs mode=%d param=%d nodes=%lld\n",(t1.tv_sec-t0.tv_sec)+(t1.tv_nsec-t0.tv_nsec)/1e9,mode,param,nodes);
  // build transform list
  int transforms[48][3][3];int ntrans=0;
  {
    int perms[6][3]={{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    for(int pi=0;pi<6;pi++) for(int s0=-1;s0<=1;s0+=2)for(int s1=-1;s1<=1;s1+=2)for(int s2=-1;s2<=1;s2+=2){
      int M[3][3]={{0,0,0},{0,0,0},{0,0,0}};
      int signs[3]={s0,s1,s2};
      for(int i=0;i<3;i++) M[i][perms[pi][i]]=signs[i];
      int det=M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1])-M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0])+M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);
      if(mode==1&&param==24&&det<0) continue;
      memcpy(transforms[ntrans],M,sizeof M);ntrans++;
    }
  }
  g_total_nodes=0;
  for(int idx=1;idx<=maxcubes;idx++){
    char pathbuf[512],facelets[128];
    snprintf(pathbuf,sizeof pathbuf,"%s/i%03d/cube.txt",dir,idx);
    FILE *f=fopen(pathbuf,"r");
    if(!f){perror(pathbuf);return 1;}
    if(!fgets(facelets,sizeof facelets,f)){fclose(f);return 1;}
    fclose(f);
    facelets[strcspn(facelets,"\r\n")]=0;
    if(!from_facelets(facelets,&g_orig)){printf("i%03d invalid\n",idx);return 1;}
    g_bestlen=23;
    clock_gettime(CLOCK_MONOTONIC,&t0);
    if(mode==0){
      d1_offset=param;
      for(int ri=0;ri<3;ri++)for(int inv=0;inv<2;inv++){
        int r=search_view(facelets,ROT[ri],inv,nodes,NULL,0);
        if(r<0){printf("i%03d FAIL r=%d\n",idx,r);return 1;}
      }
    }else if(mode==1){
      for(int ti=0;ti<ntrans;ti++)for(int inv=0;inv<2;inv++){
        int r=search_view(facelets,transforms[ti],inv,nodes,NULL,0);
        if(r<0){printf("i%03d FAIL ti=%d inv=%d r=%d\n",idx,ti,inv,r);return 1;}
      }
    }else if(mode==2||mode==4){
      uint64_t hash=1469598103934665603ULL;
      for(int i=0;i<54;i++){hash^=(uint8_t)facelets[i];hash*=1099511628211ULL;}
      for(int restart=0;restart<param;restart++){
        shuffle_next(hash+0x9e3779b97f4a7c15ULL*(restart+1));
        int r;
        if(mode==2){
          int view=restart%6;
          r=search_view(facelets,ROT[view/2],view%2,nodes,NULL,0);
        }else{
          int view=restart%(ntrans*2);
          r=search_view(facelets,transforms[view/2],view%2,nodes,NULL,0);
        }
        if(r<0){printf("i%03d FAIL restart=%d r=%d\n",idx,restart,r);return 1;}
      }
      restore_next();
    }else if(mode==3){
      // premoves depth param; views: depth1 -> 6 views, depth2 -> identity+inverse
      int seqs[300][2];int nseq=0;
      if(param==1){for(int m=0;m<18;m++){seqs[nseq][0]=m;seqs[nseq][1]=-1;nseq++;}}
      else{for(int a=0;a<18;a++)for(int b=0;b<18;b++)if(b/3!=a/3){seqs[nseq][0]=a;seqs[nseq][1]=b;nseq++;}}
      for(int si=0;si<nseq;si++){
        Cube c=g_orig;int plen=param;
        int8_t prefix[2];
        for(int i=0;i<plen;i++){prefix[i]=seqs[si][i];cube_turn(&c,prefix[i]);}
        char fl2[55];to_facelets(&c,fl2);
        int nviews=(param==1?6:2);
        for(int view=0;view<nviews;view++){
          int r=search_view(fl2,ROT[view/2],view%2,nodes,prefix,plen);
          if(r<0){printf("i%03d FAIL seq=%d view=%d r=%d\n",idx,si,view,r);return 1;}
        }
      }
    }else if(mode==5){
      int plan=param;
      // stage helpers via macros not possible; inline loops per plan
      if(plan==1||plan==3||plan==4||plan==5){
        long long n=(plan==1?10000000:3000000);
        for(int ri=0;ri<3;ri++)for(int inv=0;inv<2;inv++){
          int r=search_view(facelets,ROT[ri],inv,n,NULL,0);
          if(r<0){printf("FAIL\n");return 1;}
        }
      }
      if(plan==2||plan==3||plan==5){
        long long n=(plan==2?750000:plan==3?500000:250000);
        for(int m=0;m<18;m++){
          Cube c=g_orig;int8_t prefix[1]={(int8_t)m};cube_turn(&c,m);
          char fl2[55];to_facelets(&c,fl2);
          for(int view=0;view<6;view++){
            int r=search_view(fl2,ROT[view/2],view%2,n,prefix,1);
            if(r<0){printf("FAIL premove\n");return 1;}
          }
        }
      }
      if(plan==4||plan==5){
        long long n=(plan==4?500000:250000);
        for(int ti=0;ti<ntrans;ti++)for(int inv=0;inv<2;inv++){
          int r=search_view(facelets,transforms[ti],inv,n,NULL,0);
          if(r<0){printf("FAIL trans\n");return 1;}
        }
      }
      if(plan==6){
        uint64_t hash=1469598103934665603ULL;
        for(int i=0;i<54;i++){hash^=(uint8_t)facelets[i];hash*=1099511628211ULL;}
        for(int restart=0;restart<160;restart++){
          shuffle_next(hash+0x9e3779b97f4a7c15ULL*(restart+1));
          int view=restart%(ntrans*2);
          int r=search_view(facelets,transforms[view/2],view%2,500000,NULL,0);
          if(r<0){printf("FAIL shuffle\n");return 1;}
        }
        restore_next();
      }
      if(plan==7){
        for(int a=0;a<18;a++)for(int b=0;b<18;b++)if(b/3!=a/3){
          Cube c=g_orig;int8_t prefix[2]={(int8_t)a,(int8_t)b};
          cube_turn(&c,a);cube_turn(&c,b);
          char fl2[55];to_facelets(&c,fl2);
          for(int view=0;view<2;view++){
            int r=search_view(fl2,ROT[view/2],view%2,150000,prefix,2);
            if(r<0){printf("FAIL premove2\n");return 1;}
          }
        }
      }

      if(plan>=8){
        long long nodesA=(plan==11||plan==13)?250000:400000;
        long long nodesB=(plan==11||plan==12)?500000:750000;
        // stage A premoves
        for(int m=0;m<18;m++){
          Cube c=g_orig;int8_t prefix[1]={(int8_t)m};cube_turn(&c,m);
          char fl2[55];to_facelets(&c,fl2);
          for(int view=0;view<6;view++){
            int r=search_view(fl2,ROT[view/2],view%2,nodesA,prefix,1);
            if(r<0){printf("FAIL A\n");return 1;}
          }
        }
        if(g_bestlen>=19){
          if(plan==8||plan==10){
            for(int ti=0;ti<ntrans;ti++)for(int inv=0;inv<2;inv++){
              int r=search_view(facelets,transforms[ti],inv,500000,NULL,0);
              if(r<0){printf("FAIL B trans\n");return 1;}
            }
          }
          if(plan==9||plan>=11){
            uint64_t hash=1469598103934665603ULL;
            for(int i=0;i<54;i++){hash^=(uint8_t)facelets[i];hash*=1099511628211ULL;}
            int si=0;
            for(int m=0;m<18;m++){
              Cube c=g_orig;int8_t prefix[1]={(int8_t)m};cube_turn(&c,m);
              char fl2[55];to_facelets(&c,fl2);
              for(int view=0;view<6;view++){
                shuffle_next(hash+0x1234567ULL*(si+1));
                int r=search_view(fl2,ROT[view/2],view%2,nodesB,prefix,1);
                si++;
                if(r<0){printf("FAIL B shuffle premove\n");return 1;}
              }
            }
            restore_next();
          }
          if(plan==10){
            // also shuffled premoves after transforms if still >=19
            if(g_bestlen>=19){
              uint64_t hash=1469598103934665603ULL;
              for(int i=0;i<54;i++){hash^=(uint8_t)facelets[i];hash*=1099511628211ULL;}
              int si=0;
              for(int m=0;m<18;m++){
                Cube c=g_orig;int8_t prefix[1]={(int8_t)m};cube_turn(&c,m);
                char fl2[55];to_facelets(&c,fl2);
                for(int view=0;view<6;view++){
                  shuffle_next(hash+0xabcdefULL*(si+1));
                  int r=search_view(fl2,ROT[view/2],view%2,500000,prefix,1);
                  si++;
                  if(r<0){printf("FAIL B2\n");return 1;}
                }
              }
              restore_next();
            }
          }
        }
      }
    }

    else if(mode==6){
      // nodes arg = temp_milli, param = rollouts per view
      uint64_t hash=1469598103934665603ULL;
      for(int i=0;i<54;i++){hash^=(uint8_t)facelets[i];hash*=1099511628211ULL;}
      for(int ri=0;ri<3;ri++)for(int inv=0;inv<2;inv++){
        char rot[55];int relabel[6];
        int det=transform_facelets(facelets,ROT[ri],rot,relabel);
        Cube cube; if(!from_facelets(rot,&cube)){printf("rot invalid\n");return 1;}
        int inv_relabel[6];for(int k=0;k<6;k++)inv_relabel[relabel[k]]=k;
        Cube target; if(inv)inverse_cube(&cube,&target);else target=cube;
        int8_t moves[64];long long spent=0;
        int len=rollout_search(&target,g_bestlen,param,hash+ri*2+inv,(int)nodes,16,moves,&spent);
        g_total_nodes+=spent;
        if(len>0){
          int8_t conv[64];
          for(int i=0;i<len;i++){
            int m=inv?moves[len-1-i]:moves[i];
            int face=m/3,p=m%3;
            if(inv)p=(p==0?2:p==2?0:1);
            if(det<0)p=(p==0?2:p==2?0:1);
            conv[i]=inv_relabel[face]*3+p;
          }
          if(consider(conv,len)<0){printf("FAIL rollout verify\n");return 1;}
        }
      }
      if(getenv("STATS")){printf("  rollouts probes=%lld p2=%lld p1steps=%lld sumdist:",stat_probes,stat_p2_nodes,stat_p1_nodes);for(int s=12;s<26;s++)printf(" %d:%lld",s,stat_sum[s]);printf(" d1:");for(int s=6;s<18;s++)printf(" %d:%lld",s,stat_d1[s]);printf("\n");}
    }
    clock_gettime(CLOCK_MONOTONIC,&t1);
    double dt=(t1.tv_sec-t0.tv_sec)+(t1.tv_nsec-t0.tv_nsec)/1e9;
    printf("i%03d len=%d time=%.3fs moves:",idx,g_bestlen,dt);
    for(int i=0;i<g_bestlen;i++) printf(" %c%s",FACES[g_bestmoves[i]/3],g_bestmoves[i]%3==0?"":g_bestmoves[i]%3==1?"2":"'");
    printf("\n");fflush(stdout);
  }
  printf("total_nodes=%lld\n",g_total_nodes);
  return 0;
}
#endif
