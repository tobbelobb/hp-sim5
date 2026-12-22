for(const f of ['pc0','pc1']){const {PrintSurface}=await import(`/tmp/review1/${f}.mjs`);
for(const travel of [0,.001,.002]){const s=new PrintSurface({width:.0008,height:.0004});const side=.02,st=1e-4,n=200;let t=0,low=0,worst=0;
for(let L=1;L<=10;L++){const o=travel*L; for(let i=0;i<4*n;i++){let q=(i*st+o)%(4*side);const c=Math.floor(q/side+1e-9),r=q-c*side;const [x,y]=[[r,0],[side,r],[side-r,side],[0,side-r]][c%4];const z=.0004*L,e={pos:[x,y,z]};s.deposit(e,t+=.002);const d=z-.0002-e.landedPos[2];worst=Math.max(worst,d);if(L>1&&d>.0002)low+=st}}
console.log(f==='pc0'?'shipped rule':'rule + "nozzle has not risen"','start shifted',travel*1e3,'mm per layer: worst drop',(worst*1e3).toFixed(2),'mm, low length per layer',(low*1e3/9).toFixed(2),'mm')}}
