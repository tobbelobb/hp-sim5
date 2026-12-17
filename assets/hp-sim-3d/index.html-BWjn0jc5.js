var Ld=Object.defineProperty;var Id=(i,e,t)=>e in i?Ld(i,e,{enumerable:!0,configurable:!0,writable:!0,value:t}):i[e]=t;var fo=(i,e,t)=>Id(i,typeof e!="symbol"?e+"":e,t);import"../modulepreload-polyfill-B5Qt9EMX.js";import{W as Dd,s as Nd,V as $e,Q as en,r as Zn,S as ts,P as st,t as yn,u as _a,v as xt,h as Ds,w as Ai,A as ji,x as ei,f as ns,y as Ud,z as Zc,B as Ot,e as Zi,j as Sc,R as zt,l as In,o as Vt,p as vn,D as Fd,d as Od,g as ke,n as xi,c as $s,E as Bd,m as kd,F as Mc,H as zd,M as qn,I as th,J as $t,K as Kc,L as Hd,N as Gd,T as Ns,U as Vd,X as Ki,G as nh,Y as Wd,k as Xd,C as qd,Z as Jc,i as Yd,_ as $d,q as Qc,$ as po,a0 as ih,a1 as jd,a2 as Zd,a3 as Kd,O as Jd,b as Qd,a4 as ya,a5 as ef,a as tf}from"../cable_scene_baker-BDIf4Vv5.js";const nf={"public/usd_scenes/hp4.usda":{name:"Hangprinter version 4",machine_type:"hangprinter_4",physics_substeps:1},"public/usd_scenes/hp4_worn_bearings.usda":{name:"Hangprinter version 4 with worn bearings",machine_type:"hangprinter_4",physics_substeps:1},"public/usd_scenes/hp3.usda":{name:"Hangprinter version 3",machine_type:"hangprinter_3"},"public/usd_scenes/four_high_anchors.usda":{name:"Four High Anchors",machine_type:"skycam"},"public/usd_scenes/cubecorners.usda":{name:"CubeCorners",machine_type:"cubecorners",physics_substeps:1},"public/usd_scenes/slideprinter_multi_unit.usda":{name:"Slideprinter Multi Unit"},"public/usd_scenes/slideprinter.usda":{name:"Slideprinter",machine_type:"slideprinter"},"public/usd_scenes/slideprinter_hexagon.usda":{name:"Slideprinter Hexagon"},"public/usd_scenes/slideprinter_single_pinholes.usda":{name:"Slideprinter Single Pinholes"},"public/usd_scenes/hp5.usda":{name:"Hangprinter version 5",machine_type:"hangprinter_5"},"public/usd_scenes/hp5_pulley_reduced.usda":{name:"Hangprinter version 5 pulley reduced",machine_type:"hangprinter_5_pulley_reduced",physics_substeps:1},"public/usd_scenes/copacabana.usda":{name:"COPacabana (13.9 kg)",physics_substeps:1}},sf=JSON.parse('[{"name":"Hangprinter version 4 without line layering","nicknames":["hp4","hangprinter_4"],"scene":"public/usd_scenes/hp4.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_hp4.g","klipper_config":"public/klipper/hp4/printer-hp4-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp4_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp4_no_buildup.can"}}},{"name":"Hangprinter version 4 with line layering","nicknames":["hp4_w_line_layers","hangprinter_4_w_line_layers"],"scene":"public/usd_scenes/hp4.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_hp4_w_line_layers.g","klipper_config":"public/klipper/hp4/printer-hp4-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp4_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp4_w_line_layers.can"}}},{"name":"Hangprinter version 4 with worn bearings without line layering","nicknames":["hp4_worn_bearings","hangprinter_4_worn_bearings"],"scene":"public/usd_scenes/hp4_worn_bearings.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_hp4.g","klipper_config":"public/klipper/hp4/printer-hp4-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp4_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp4_no_buildup.can"}}},{"name":"Hangprinter version 4 with worn bearings with line layering","nicknames":["hp4_worn_bearings_w_line_layers","hangprinter_4_worn_bearings_w_line_layers"],"scene":"public/usd_scenes/hp4_worn_bearings.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_hp4_w_line_layers.g","klipper_config":"public/klipper/hp4/printer-hp4-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp4_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp4_w_line_layers.can"}}},{"name":"Hangprinter version 3 without line layering","nicknames":["hp3","hangprinter_3"],"scene":"public/usd_scenes/hp3.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_hp3.g","klipper_config":"public/klipper/hp3/printer-hp3-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp3_no_buildup.can","klipper":"public/mcu_commands/hp3/Hangprinter_logo6_no_buildup.serial"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp3_no_buildup.can","klipper":"public/mcu_commands/hp3/draw_squares_bigger_no_buildup.serial"}}},{"name":"Hangprinter version 3 with line layering","nicknames":["hp3_w_line_layers","hangprinter_3_w_line_layers"],"scene":"public/usd_scenes/hp3.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_hp3_w_line_layers.g","klipper_config":"public/klipper/hp3/printer-hp3-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp3_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp3_w_line_layers.can","klipper":"public/mcu_commands/hp3/draw_squares_bigger_buildup.serial"}}},{"name":"Four High Anchors without line layering","nicknames":["four_high_anchors","skycam"],"scene":"public/usd_scenes/four_high_anchors.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_skycam.g","klipper_config":"public/klipper/skycam/printer-skycam-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_skycam_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_skycam_no_buildup.can"}}},{"name":"Four High Anchors with line layering","nicknames":["four_high_anchors_w_line_layers","skycam_w_line_layers"],"scene":"public/usd_scenes/four_high_anchors.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_skycam_w_line_layers.g","klipper_config":"public/klipper/skycam/printer-skycam-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_skycam_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_skycam_w_line_layers.can"}}},{"name":"CubeCorners without line layering","nicknames":["cubecorners"],"scene":"public/usd_scenes/cubecorners.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_cubecorners.g","klipper_config":"public/klipper/cubecorners/printer-cubecorners-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_cubecorners_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_cubecorners_no_buildup.can"}}},{"name":"CubeCorners with line layering","nicknames":["cubecorners_w_line_layers"],"scene":"public/usd_scenes/cubecorners.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_cubecorners_w_line_layers.g","klipper_config":"public/klipper/cubecorners/printer-cubecorners-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_cubecorners_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_cubecorners_w_line_layers.can"}}},{"name":"Slideprinter Multi Unit without line layering","nicknames":["slideprinter_multi_unit"],"scene":"public/usd_scenes/slideprinter_multi_unit.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_slideprinter.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_no_buildup.can"}}},{"name":"Slideprinter Multi Unit with line layering","nicknames":["slideprinter_multi_unit_w_line_layers"],"scene":"public/usd_scenes/slideprinter_multi_unit.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_slideprinter_w_line_layers.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_w_line_layers.can"}}},{"name":"Slideprinter without line layering","nicknames":["slideprinter"],"scene":"public/usd_scenes/slideprinter.usda","autocal_scene":"public/usd_scenes/calibration/slideprinter.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_slideprinter.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_no_buildup.can"}}},{"name":"Slideprinter with line layering","nicknames":["slideprinter_w_line_layers"],"scene":"public/usd_scenes/slideprinter.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_slideprinter_w_line_layers.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_w_line_layers.can","klipper":"public/mcu_commands/slideprinter/Hangprinter_logo6_buildup.serial"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_w_line_layers.can"}}},{"name":"Slideprinter Hexagon without line layering","nicknames":["slideprinter_hexagon"],"scene":"public/usd_scenes/slideprinter_hexagon.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_slideprinter.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_no_buildup.can"}}},{"name":"Slideprinter Hexagon with line layering","nicknames":["slideprinter_hexagon_w_line_layers"],"scene":"public/usd_scenes/slideprinter_hexagon.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_slideprinter_w_line_layers.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_w_line_layers.can"}}},{"name":"Slideprinter Single Pinholes without line layering","nicknames":["slideprinter_single_pinholes"],"scene":"public/usd_scenes/slideprinter_single_pinholes.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_slideprinter.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_no_buildup.can"}}},{"name":"Slideprinter Single Pinholes with line layering","nicknames":["slideprinter_single_pinholes_w_line_layers"],"scene":"public/usd_scenes/slideprinter_single_pinholes.usda","line_layering":true,"rrf_config":"RRF/run/vsd/sys/config_slideprinter_w_line_layers.g","klipper_config":"public/klipper/slideprinter/printer-slideprinter-linux-mcu-with-buildup.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"rrf":"public/RRF_CAN_commands/Hangprinter_logo6_slideprinter_w_line_layers.can"},"public/gcode/draw_squares_bigger.gcode":{"rrf":"public/RRF_CAN_commands/draw_squares_bigger_slideprinter_w_line_layers.can"}}},{"name":"Hangprinter version 5 without line layering","nicknames":["hp5","hangprinter_5"],"scene":"public/usd_scenes/hp5.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_hp5.g","klipper_config":"public/klipper/hp5/printer-hp5-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"klipper":"public/mcu_commands/hp5/Hangprinter_logo6_no_buildup.serial","rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp5_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"klipper":"public/mcu_commands/hp5/draw_squares_bigger_no_buildup.serial","rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp5_no_buildup.can"}}},{"name":"Hangprinter version 5 pulley reduced without line layering","nicknames":["hp5_pulley_reduced","hangprinter_5_pulley_reduced"],"scene":"public/usd_scenes/hp5_pulley_reduced.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_hp5_pulley_reduced.g","klipper_config":"public/klipper/hp5_pulley_reduced/printer-hp5_pulley_reduced-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"klipper":"public/mcu_commands/hp5_pulley_reduced/Hangprinter_logo6_no_buildup.serial","rrf":"public/RRF_CAN_commands/Hangprinter_logo6_hp5_pulley_reduced_no_buildup.can"},"public/gcode/draw_squares_bigger.gcode":{"klipper":"public/mcu_commands/hp5_pulley_reduced/draw_squares_bigger_no_buildup.serial","rrf":"public/RRF_CAN_commands/draw_squares_bigger_hp5_pulley_reduced_no_buildup.can"}}},{"name":"COPacabana (13.9 kg)","nicknames":["copacabana"],"scene":"public/usd_scenes/copacabana.usda","line_layering":false,"rrf_config":"RRF/run/vsd/sys/config_copacabana.g","klipper_config":"public/klipper/copacabana/printer-copacabana-linux-mcu.cfg","compiled_commands":{"public/gcode/Hangprinter_logo6.gcode":{"klipper":"public/mcu_commands/copacabana/Hangprinter_logo6.serial","rrf":"public/RRF_CAN_commands/Hangprinter_logo6_copacabana.can"},"public/gcode/draw_squares_bigger.gcode":{"klipper":"public/mcu_commands/copacabana/draw_squares_bigger.serial","rrf":"public/RRF_CAN_commands/draw_squares_bigger_copacabana.can"},"public/gcode/copacabana_planeA.gcode":{"rrf":"public/RRF_CAN_commands/copacabana_planeA_copacabana.can","klipper":"public/mcu_commands/copacabana_planeA.serial"}},"reference_replay":{"referencePresetKey":"copacabanaPlaneATracker","traceEntity":"Reflector","kinematicStreams":["planeAEncoders"],"streams":{"planeATargets":"public/RRF_CAN_commands/copacabana_planeA_targets.can","planeAEncoders":"public/RRF_CAN_commands/copacabana_planeA_encoders.can"}}}]'),sh={scenes:nf,machines:sf},no=sh.scenes,rh=sh.machines;function oh(i){const e=String(i).trim().toLowerCase();return rh.find(t=>t.name.toLowerCase()===e||t.nicknames.some(n=>n.toLowerCase()===e))||null}function Vr(i,e){return rh.find(t=>t.scene===i&&t.line_layering===e)||null}function rf(i){if(!i)return{};const e=oh(i);if(!e)throw new Error(`Unknown catalogue machine: ${i}`);return no[e.scene]}const ah="/hp-sim5/",of="hp4.usda";function af({baseUrl:i=ah}={}){return new Map(Object.entries(no).map(([e,{name:t}])=>{const n=e.split("/").pop();return[n,{file:n,label:t,url:va(e,{baseUrl:i}),sourceText:null,sourcePromise:null}]}))}function ch(i,{baseUrl:e=ah}={}){return`${e.endsWith("/")?e:`${e}/`}${i.replace(/^\/+/,"")}`}function va(i,e){return ch(i.replace(/^public\//,""),e)}async function cf(i=globalThis.fetch,e=globalThis){const t=await i.call(e,ch("wasm/cable_solver.wasm"));if(!t.ok)throw new Error(`Unable to load cable solver WASM: ${t.status}`);const n=await WebAssembly.compile(await t.arrayBuffer());return Nd(n),new Dd(n)}class lf{constructor({enabled:e=!1,logEverySteps:t=300,slowStepMs:n=8}={}){this.enabled=e,this.logEverySteps=t,this.slowStepMs=n,this.stepCount=0,this.windowStepCount=0,this.stepStartMs=0,this.stepTimes=[],this.systemTotals=new Map,this.systemMax=new Map,this.systemCounts=new Map}beginStep(){this.enabled&&(this.stepStartMs=performance.now())}endStep(){if(!this.enabled)return;const e=performance.now()-this.stepStartMs;this.stepTimes.push(e),this.logEverySteps>0&&this.stepTimes.length>this.logEverySteps&&this.stepTimes.shift(),this.stepCount+=1,this.windowStepCount+=1,e>=this.slowStepMs&&console.warn(`[perf] slow step: ${e.toFixed(3)} ms`),this.logEverySteps>0&&this.stepCount%this.logEverySteps===0&&(this.report(),this.resetWindow())}measureSystem(e,t){return this.measureBlock(e,t)}snapshot(){const e=[...this.stepTimes].sort((a,c)=>a-c),t=this.stepTimes.reduce((a,c)=>a+c,0)/Math.max(1,this.stepTimes.length),n=el(e,.5),s=el(e,.95),r=e[e.length-1]||0,o=[...this.systemTotals.entries()].map(([a,c])=>{const l=this.systemCounts.get(a)||0;return{system:a,calls:l,totalMs:c,avgPerCallMs:c/Math.max(1,l),avgPerStepMs:c/Math.max(1,this.windowStepCount),maxMs:this.systemMax.get(a)||0}}).sort((a,c)=>c.totalMs-a.totalMs);return{steps:this.windowStepCount,avgMs:t,p50Ms:n,p95Ms:s,maxMs:r,systems:o}}report(){const e=this.snapshot();console.log(`[perf] steps=${this.stepCount} avg=${e.avgMs.toFixed(3)}ms p50=${e.p50Ms.toFixed(3)}ms p95=${e.p95Ms.toFixed(3)}ms max=${e.maxMs.toFixed(3)}ms`),console.table(e.systems.map(t=>Object.fromEntries(Object.entries(t).map(([n,s])=>[n,typeof s=="number"&&n!=="calls"?Number(s.toFixed(4)):s]))))}resetWindow(){this.windowStepCount=0,this.stepTimes.length=0,this.systemTotals.clear(),this.systemMax.clear(),this.systemCounts.clear()}measureBlock(e,t){if(!this.enabled)return t();const n=performance.now();try{return t()}finally{this.measureSample(e,performance.now()-n)}}measureSample(e,t){this.enabled&&(this.systemTotals.set(e,(this.systemTotals.get(e)||0)+t),this.systemMax.set(e,Math.max(this.systemMax.get(e)||0,t)),this.systemCounts.set(e,(this.systemCounts.get(e)||0)+1))}}function el(i,e){if(i.length===0)return 0;const t=Math.min(i.length-1,Math.floor(i.length*e));return i[t]}const lh="hangprinterLogo",uh=.6;function uf({qualityEnabled:i=!1,showConstraintForces:e=!1,lineLayeringEnabled:t=!0,closedLoopMotorsEnabled:n=!1,physicsSubsteps:s=void 0}={}){return{machines:[],machineIdCounter:0,simDtSec:null,stageReady:!1,currentPresetKey:lh,gameControls:null,view:{scale:uh,offsetX:0,offsetY:0,offsetZ:0},navigationCursorActive:!1,panModeActive:!1,printActive:!1,fullscreenActive:!1,currentTimeScale:1,speedStatusArmed:!1,qualityEnabled:i,showConstraintForces:e,lineLayeringEnabled:t,closedLoopMotorsEnabled:n,physicsSubsteps:s,referenceOverlay:{segments:null,metadata:null,color:"#79b1e0",visible:!1,dirty:!1,key:null},jobSequenceCounter:0,activeJobId:null,lastRecordedJobId:null,currentJobDescriptor:null}}const tl=Object.freeze([{substring:"Hangprinter_logo6",presetKey:"hangprinterLogo"},{substring:"draw_squares_bigger",presetKey:"straightMovesBigger"},{substring:"draw_squares",presetKey:"straightMoves"}]),xa=Object.freeze([".txt",".serial",".csv",".can"]);function hf(i){if(typeof i!="string"||i.trim().length===0)return tl;const e=[],t=i.split(",").map(n=>n.trim()).filter(n=>n.length>0);for(const n of t){const[s,r]=n.split("=").map(o=>o.trim());s&&r&&e.push({substring:s,presetKey:r})}return e.length>0?e:tl}function df(i){if(typeof i!="string"||i.trim().length===0)return xa;const e=i.split(",").map(t=>t.trim().toLowerCase()).filter(t=>t.length>0).map(t=>t.startsWith(".")?t:`.${t}`);return e.length>0?e:xa}function ff(i){const e=i==null?void 0:i.dataset,t=hf(e==null?void 0:e.referencePresets),n=df(e==null?void 0:e.referenceExtensions);return{presets:t,extensionSet:new Set(n)}}function mo(i){const e=String(i??"").trim().toLowerCase(),t=e.lastIndexOf(".");return t>0?e.slice(0,t):e}function pf(i,e,t=new Set(xa)){const n=String(i??"").trim().toLowerCase(),s=n.lastIndexOf(".");if(s<=0||!t.has(n.slice(s)))return null;const r=mo(n);let o=null;for(const a of e){const c=mo(a);c&&r.includes(c)&&(!o||c.length>mo(o).length)&&(o=a)}return o}const Wr=1e-12,mn=i=>!!i&&Number.isFinite(i.x)&&Number.isFinite(i.y)&&Number.isFinite(i.z);function mf(i){for(let e=0;e<i.length-2;e+=1)if(mn(i[e]))for(let t=e+1;t<i.length-1;t+=1){if(!mn(i[t]))continue;const n=i[t].clone().subtract(i[e]);if(!(n.lengthSq()<=Wr)){for(let s=t+1;s<i.length;s+=1)if(mn(i[s])&&n.clone().cross(i[s].clone().subtract(i[e])).lengthSq()>Wr)return[e,t,s]}}return null}function hh(i,e,t){const n=e.clone().subtract(i);if(n.lengthSq()<=Wr)return null;n.normalize();const s=n.clone().cross(t.clone().subtract(i));return s.lengthSq()<=Wr?null:(s.normalize(),[n,s.clone().cross(n).normalize(),s])}function gf(i){const[e,t,n,s,r,o,a,c,l]=i,d=e+r+l;if(d>0){const h=Math.sqrt(d+1)*2;return new en((c-o)/h,(n-a)/h,(s-t)/h,.25*h).normalize()}if(e>r&&e>l){const h=Math.sqrt(1+e-r-l)*2;return new en(.25*h,(t+s)/h,(n+a)/h,(c-o)/h).normalize()}if(r>l){const h=Math.sqrt(1+r-e-l)*2;return new en((t+s)/h,.25*h,(o+c)/h,(n-a)/h).normalize()}const u=Math.sqrt(1+l-e-r)*2;return new en((n+a)/u,(o+c)/u,.25*u,(s-t)/u).normalize()}const nl=new WeakMap;function _f(i){let e=nl.get(i);if(e!==void 0)return e;const t=mf(i);if(!t)e=null;else{const[n,s,r]=t,o=hh(i[n],i[s],i[r]);e=o?{i:n,j:s,k:r,rest:o}:null}return nl.set(i,e),e}function dh(i,e,t,n){if(!Array.isArray(i)||i.length<3||!mn(e))return new en;if(t.length!==i.length)return new en;const s=_f(i);if(!s)return new en;const r=Zn(n,t[s.i]),o=Zn(n,t[s.j]),a=Zn(n,t[s.k]);if(!mn(r)||!mn(o)||!mn(a))return new en;const c=r.clone().subtract(e),l=o.clone().subtract(e),d=a.clone().subtract(e),u=hh(c,l,d);if(!u)return new en;const h=s.rest,f=[u[0].x*h[0].x+u[1].x*h[1].x+u[2].x*h[2].x,u[0].x*h[0].y+u[1].x*h[1].y+u[2].x*h[2].y,u[0].x*h[0].z+u[1].x*h[1].z+u[2].x*h[2].z,u[0].y*h[0].x+u[1].y*h[1].x+u[2].y*h[2].x,u[0].y*h[0].y+u[1].y*h[1].y+u[2].y*h[2].y,u[0].y*h[0].z+u[1].y*h[1].z+u[2].y*h[2].z,u[0].z*h[0].x+u[1].z*h[1].x+u[2].z*h[2].x,u[0].z*h[0].y+u[1].z*h[1].y+u[2].z*h[2].y,u[0].z*h[0].z+u[1].z*h[1].z+u[2].z*h[2].z];return gf(f)}class vt{constructor(){this.extrusions=[],this.effectorCenterPos=new $e(0,0,0),this.centerPos=new $e(0,0,0),this.tipPos=null,this.coldEndPos=null,this.machineEffectorCenters={},this.machineCenters={},this.machineTips={},this.machineColdEnds={},this.centerSources={},this.centerSourceOffsets={},this.centerOffsets={},this.tipOffsets={},this.coldEndOffsets={}}}class fh{constructor(){this._cachedVersion=-1,this._cachedWorld=null,this._extruderComp=null,this._spoolEntities=null,this._spoolMachineIds=null}_syncCache(e){if(this._cachedWorld===e&&this._cachedVersion===e.structureVersion)return;this._cachedWorld=e,this._cachedVersion=e.structureVersion;const t=e.query([vt])[0];if(this._extruderComp=t!==void 0?e.getComponent(t,vt):null,!this._extruderComp){this._spoolEntities=null,this._spoolMachineIds=null;return}const n=e.query([ts,st]);this._spoolEntities=n,this._spoolMachineIds=n.map(s=>{var r;return((r=e.getComponent(s,yn))==null?void 0:r.id)||"default"})}update(e,t){var C,I;this._syncCache(e);const n=this._extruderComp;if(!n)return;const s=this._spoolEntities,r=this._spoolMachineIds;let o=null;const a=()=>{if(o)return o;const x={},v={};for(let b=0;b<s.length;b+=1){const P=Zn(e,s[b]);if(!P)continue;const N=r[b];x[N]=(x[N]??new $e).add(P),v[N]=(v[N]??0)+1}return o={sumByMachine:x,countByMachine:v},o},c=x=>x&&typeof x=="object"?x:{},l=c(n.centerSources),d=n.centerOffsets&&typeof n.centerOffsets=="object"?n.centerOffsets:c(n.extruderOffsets),u=c(n.centerSourceOffsets),h=c(n.tipOffsets),f=c(n.coldEndOffsets),g={},_={},m={},p={},E=(x,v,b=null)=>{const P=K=>b?b.transformVector(K):K;g[x]=v.clone();const N=v.clone();mn(d[x])&&N.add(P(d[x])),_[x]=N;const k=N.clone();mn(h[x])&&k.add(P(h[x])),m[x]=k,mn(f[x])&&(p[x]=N.clone().add(P(f[x])))},S=x=>{if(!Array.isArray(x)||x.length===0)return null;const v=new $e;let b=0;for(const P of x){const N=Zn(e,P);N&&(v.add(N),b+=1)}return b>0?v.scale(1/b):null},y=Object.keys(l);for(const x of y){const v=l[x];let b=S(v);if(!b){const{sumByMachine:P,countByMachine:N}=a();P[x]&&N[x]>0&&(b=P[x].clone().scale(1/N[x]))}if(b){const P=dh(u[x],b,v,e);E(x,b,P)}}let A=y.length===0;if(!A){for(let x=0;x<r.length;x+=1)if(!_[r[x]]){A=!0;break}}if(A){const{sumByMachine:x,countByMachine:v}=a();for(const b of Object.keys(x))!_[b]&&v[b]>0&&E(b,x[b].clone().scale(1/v[b]))}const T=Object.keys(_);if(T.length>0){n.machineEffectorCenters=g,n.machineCenters=_,n.machineTips=m,n.machineColdEnds=p;const x=(y.length>0?y:T).find(v=>_[v])||T[0];n.effectorCenterPos=(g[x]||_[x]).clone(),n.centerPos=_[x].clone(),n.tipPos=(m[x]||_[x]).clone(),n.coldEndPos=((I=(C=p[x])==null?void 0:C.clone)==null?void 0:I.call(C))||null}}}const ph="closedLoopMotorsEnabled",Sa="kinematicMotors",fs=new WeakMap;function yf(i,e,t){const n=i.getComponent(e,xt);n&&(n.torqueMode=!0,n.targetTorque=t)}function vf(i,e){const t=i.getComponent(e,xt);t&&(t.torqueMode=!1,t.targetTorque=0)}function xf(i,e,t){if(!i||!Number.isFinite(t))return;const n=i.getComponent(e,ei),s=i.getComponent(e,ns);if(!n||!(s!=null&&s.quaternion))return;const r=Ud(i,e,n);if(r){const a=Zc(r.localSpoolState,null,t);r.member.localOrientation.set(a),s.quaternion.multiplyQuaternions(r.bodyOrientation,a).normalize()}else s.quaternion.set(Zc(n,null,t));const o=i.getComponent(e,ji);o!=null&&o.omega&&o.omega.set({x:0,y:0,z:0})}function il(i,e){if(!i)return;const t=!!e,n=i.getResource(Sa)===!0;i.setResource(Sa,t);let s=t!==n;const r=i.getResource("cableSolverBackend");s&&(r!=null&&r.invalidate)&&r.invalidate();const o=_a(0);for(const a of i.query([ts,xt])){const c=i.getComponent(a,Ds);if(t){c&&(fs.has(c)||fs.set(c,{inertiaTensor:Ai(c.inertiaTensor),invInertiaTensor:Ai(c.invInertiaTensor),inertia:c.inertia,invInertia:c.invInertia}),c.inertiaTensor=Ai(o),c.tensor=c.inertiaTensor,c.invInertiaTensor=Ai(o),c.inverseInertiaTensor=c.invInertiaTensor,c.inertia=0,c.invInertia=0,s=!0);const l=i.getComponent(a,ji);l!=null&&l.omega&&l.omega.set({x:0,y:0,z:0})}else if(c&&fs.has(c)){const l=fs.get(c);c.inertiaTensor=Ai(l.inertiaTensor),c.tensor=c.inertiaTensor,c.invInertiaTensor=Ai(l.invInertiaTensor),c.inverseInertiaTensor=c.invInertiaTensor,c.inertia=l.inertia,c.invInertia=l.invInertia,fs.delete(c),s=!0}}s&&(r!=null&&r.invalidate)&&r.invalidate()}function Sf(i){return(i==null?void 0:i.action)==="gcode"?i.command??null:(i==null?void 0:i.action)==="idle"?{type:"Idle",steps:i.steps}:null}function ps(i){if((i==null?void 0:i.type)!=="Idle")return 1;const e=Math.floor(Number(i.steps));return Number.isFinite(e)&&e>0?e:0}const Mf="simulationPlayback";class Vs{constructor(){this._commands=[],this.commandHead=0,this._headIdleSteps=0,this._idleExtraSteps=0,this.commandCompactThreshold=1024,this.onWorkerDrained=null,this.drainingFileJob=!1,this.commandStepPending=!1,this.waitForWorker=!1,Object.defineProperty(this,"commands",{configurable:!0,enumerable:!0,get:()=>this._commands,set:e=>{this.cancelWorkerDrain(),this._commands=e&&typeof e.length=="number"?Array.from(e):[],this.commandHead=0,this._headIdleSteps=0,this._recountIdleExtraSteps()}}),this.axisToEntity={},this.machineIds=null,this.extraStreams=[],this.originEpoch=0,this._sent={},this._sentRebased=!1,this.wasPaused=!1,this.baseHighWaterMark=320,this.baseLowWaterMark=160,this.highWaterMark=this.baseHighWaterMark,this.lowWaterMark=this.baseLowWaterMark,this.fastModeActive=!1,this.history=[],this.recordHistory=!0,this.onCommandExecuted=null,this.onExtrusion=null,this.playbackMode="linear",this.asapModeActive=!1,this._worker=null,Object.defineProperty(this,"worker",{configurable:!0,enumerable:!0,get:()=>this._worker,set:e=>{if(this.cancelWorkerDrain(),this._worker=e||null,this.waitForWorker=!1,this.wasPaused=!1,this.fastModeActive=!1,!(!this._worker||typeof this._worker.postMessage!="function"))try{this._worker.postMessage({type:"set_asap_mode",enable:this.asapModeActive}),this._worker.postMessage({type:"set_fast_mode",enable:!1})}catch(t){console.warn("RemoteSpoolSystem: unable to sync playback pacing on worker.",t)}}})}get streams(){return[this,...this.extraStreams]}setStreams(e=[null]){const t=n=>JSON.stringify(n.map(s=>s??null));if(t(e)===t(this.streams.map(n=>n.machineIds))){for(const n of this.streams)n.axisToEntity={};return}this.machineIds=e[0]??null,this.extraStreams=e.slice(1).map(n=>{const s=new Vs;return s.machineIds=n,s.onCommandExecuted=this.onCommandExecuted,s.onExtrusion=this.onExtrusion,s}),this.resetAxisMapping()}isDrained(){return this.streams.every(e=>!e.worker&&!e.onWorkerDrained&&e.getQueueLength()===0)}hasActiveFileJob(){return this.extraStreams.length>0||this.streams.some(e=>!!(e.worker&&e.waitForWorker||e.onWorkerDrained&&e.drainingFileJob))}hasMotionProducer(){return this.hasActiveFileJob()||this.streams.some(e=>!!e.worker)}sentAngles(e){return this._ensureAxisMapping(e),Object.fromEntries(Object.entries(this.axisToEntity).map(([t,n])=>{var s;return[t,this._sent[t]??(this._sentRebased?0:((s=e.getComponent([n].flat()[0],xt))==null?void 0:s.commandedAngle)??0)]}))}_noteSent(e){var t;e.type==="Frame"?(t=e.commands)==null||t.forEach(n=>n&&this._noteSent(n)):e.type==="Rebase reference"?(this._sent={...e},this._sentRebased=!0):e.type==="Move"&&Object.assign(this._sent,e.axes??e)}resetAxisMapping(){this.originEpoch+=1;for(const e of this.streams)e.axisToEntity={}}_ensureAxisMapping(e){var n;if(Object.keys(this.axisToEntity).length!==0)return;const t=e.query([ts,ei]);for(const s of t){const r=e.getComponent(s,ei);r!=null&&r.axis&&(this.machineIds&&!this.machineIds.includes((n=e.getComponent(s,yn))==null?void 0:n.id)||(this.axisToEntity[r.axis]||(this.axisToEntity[r.axis]=[]),this.axisToEntity[r.axis].push(s)))}}_recountIdleExtraSteps(){var t;let e=-this._headIdleSteps;for(let n=this.commandHead;n<this._commands.length;n+=1)((t=this._commands[n])==null?void 0:t.type)==="Idle"&&(e+=ps(this._commands[n])-1);this._idleExtraSteps=e}addIdleSteps(e=1){var s;const t=Math.floor(Number(e));if(!Number.isFinite(t)||t<=0)return;const n=this._commands.length-1;if(n>=this.commandHead&&((s=this._commands[n])==null?void 0:s.type)==="Idle"){this._commands[n]={type:"Idle",steps:ps(this._commands[n])+t},this._idleExtraSteps+=t;return}this._commands.push({type:"Idle",steps:t}),this._idleExtraSteps+=t-1}addCommand(e){if(e){if(this._noteSent(e),e.type==="Idle"){this.addIdleSteps(e.steps??1);return}if(e.type==="Frame"){const t=Array.isArray(e.commands)?e.commands.filter(Boolean):[];if(t.length===0){this.addIdleSteps(1);return}this._commands.push(t.length===1?t[0]:{type:"Frame",commands:t});return}this._commands.push(e)}}clearPlaybackState(){this.originEpoch+=1,this._sent={},this._sentRebased=!1,this.history=[],this.clearCommandQueue()}_cloneCommand(e){return(e==null?void 0:e.type)==="Frame"&&Array.isArray(e.commands)?{...e,commands:e.commands.map(t=>({...t}))}:{...e}}getPlaybackState(){const e=this._commands.slice(this.commandHead).map(t=>this._cloneCommand(t));return this._headIdleSteps>0&&(e[0].steps=ps(e[0])-this._headIdleSteps),{history:this.history.map(t=>this._cloneCommand(t)),queue:e}}setPlaybackState(e={}){const t=Array.isArray(e.history)?e.history:[],n=Array.isArray(e.queue)?e.queue:[];this.history=t.map(s=>this._cloneCommand(s)),this.commands=n.map(s=>this._cloneCommand(s))}setCommandExecutedListener(e){for(const t of this.streams)t.onCommandExecuted=typeof e=="function"?e:null}setExtrusionListener(e){for(const t of this.streams)t.onExtrusion=typeof e=="function"?e:null}getQueueLength(){const e=this._commands.length-this.commandHead+this._idleExtraSteps;return e>0?e:0}clearCommandQueue(){this.cancelWorkerDrain(),this._commands.length=0,this.commandHead=0,this._headIdleSteps=0,this._idleExtraSteps=0}cancelWorkerDrain(){this.onWorkerDrained=null}finishWorker(e){const t=this.waitForWorker;this.worker=null,this.onWorkerDrained=e,this.drainingFileJob=t,this._notifyWorkerDrained()}afterPhysicsStep(){for(const e of this.streams)e.commandStepPending=!1,e._notifyWorkerDrained()}_notifyWorkerDrained(){if(!this.onWorkerDrained||this.commandStepPending||this.getQueueLength()>0)return;const e=this.onWorkerDrained;this.cancelWorkerDrain(),e()}_compactCommands(e=!1){if(this.commandHead===0)return;const t=this._commands.length-this.commandHead;if(!e){const n=this.commandHead>=this.commandCompactThreshold,s=this.commandHead>=t;if(!n&&!s)return}t>0?this._commands.splice(0,this.commandHead):this._commands.length=0,this.commandHead=0}_processCommand(e,t,n={}){if(!t)return;const{recordHistory:s=this.recordHistory,emitEvents:r=!0}=n,a=s||r&&this.onCommandExecuted?{...t}:null;if(s&&this.history.push(a),r&&this.onCommandExecuted)try{this.onCommandExecuted(a)}catch(m){console.warn("RemoteSpoolSystem: command listener threw",m)}const c=(t==null?void 0:t.type)||"",l=new Set,d=new Map,u=e.getResource("machineColors"),h=e.getComponentStore?e.getComponentStore(yn):null,f=e.getComponentStore?e.getComponentStore(Ot):null,g=e.getComponentStore?e.getComponentStore(xt):null;if(c==="SetTorqueMode"||c==="SetPositionMode"){const m=t.axis,p=this.axisToEntity[m],E=Array.isArray(p)?p:p!==void 0?[p]:[];for(const S of E)c==="SetTorqueMode"?yf(e,S,t.torqueNm||0):vf(e,S);return}if(c==="Rebase reference"){for(const[m,p]of Object.entries(this.axisToEntity)){const E=t[m]??0;for(const S of[p].flat()){const y=e.getComponent(S,xt);y&&(y.deltaAngle+=E-y.commandedAngle,y.commandedAngle=E)}}return}for(const m of Object.keys(this.axisToEntity)){const p=t[m]??(t.axes?t.axes[m]:void 0);if(p===void 0)continue;const E=this.axisToEntity[m];if(!E||Array.isArray(E)&&E.length===0)continue;const S=Array.isArray(E)?E:[E];for(const y of S){if(y==null)continue;const A=h?h.get(y):e.getComponent(y,yn),T=(A==null?void 0:A.id)||null;if(T){if(l.add(T),!d.has(T)){let C=null;if(u&&typeof u.get=="function"){const I=u.get(T);I&&typeof I.extrusionColor=="string"&&I.extrusionColor.length>0&&(C=I.extrusionColor)}if(!C){const I=f?f.get(y):e.getComponent(y,Ot);I!=null&&I.color&&(C=I.color)}C&&d.set(T,C)}if(c==="Move"){const C=g?g.get(y):e.getComponent(y,xt);if(C!=null){if(C.torqueMode)continue;C.commandedAngle=p,e.getResource(Sa)===!0&&xf(e,y,C.commandedAngle-C.deltaAngle)}}if(c==="Add to reference"){const C=g?g.get(y):e.getComponent(y,xt);C&&(C.deltaAngle+=p)}}}}const _=Array.from(l);if(s&&_.length>0&&(a.__touchedMachines=_),t.E!==void 0&&t.E>0){const m=e.getComponentStore?e.getComponentStore(vt):null;let p=null;if(m&&m.size>0){const S=m.values().next();S.done||(p=S.value)}else for(const E of e.query([vt])){p=e.getComponent(E,vt);break}if(p!=null){const E=Array.isArray(t.__touchedMachines)?t.__touchedMachines:null;let S=l.size>0?Array.from(l):[];S.length===0&&E&&E.length>0&&(S=E.slice());const y=p.machineTips||{},A=p.machineCenters||{},T=Object.keys(y),C=Object.keys(A);S.length===0&&T.length===1?S=[T[0]]:S.length===0&&C.length===1&&(S=[C[0]]);for(const I of S){if(!I)continue;let x=y[I];if(x||(x=A[I]),!x)if(T.length===0&&C.length===0&&p.tipPos)x=p.tipPos;else if(C.length===0&&p.centerPos)x=p.centerPos;else continue;let v=d.get(I)||null;if(!v&&u&&typeof u.get=="function"){const P=u.get(I);P&&typeof P.extrusionColor=="string"&&P.extrusionColor.length>0&&(v=P.extrusionColor)}if(!x)continue;const b={pos:[x.x,x.y,Number.isFinite(x.z)?x.z:0],length:t.E,machineId:I,color:v};if(p.extrusions.push(b),r&&this.onExtrusion)try{this.onExtrusion(b)}catch(P){console.warn("RemoteSpoolSystem: extrusion listener threw",P)}}}}}syncPlaybackMode(e){for(const t of this.streams)t._syncStreamPlaybackMode(e)}_syncStreamPlaybackMode(e){const t=e.getResource(Mf)||null,n=(t==null?void 0:t.mode)==="asap"?"asap":"linear";if(n!==this.playbackMode&&(this.playbackMode=n,this.asapModeActive=n==="asap",this.worker))try{this.worker.postMessage({type:"set_asap_mode",enable:this.asapModeActive})}catch(s){console.warn("RemoteSpoolSystem: unable to toggle ASAP mode on worker.",s)}}isWaitingForWorker(){return!!(this.worker&&this.waitForWorker&&this.getQueueLength()===0)}syncWorkers(e){for(const t of this.streams)t._syncStreamWorker(e)}pauseWorkers(){for(const e of this.streams)e.worker&&!e.wasPaused&&(e.worker.postMessage({type:"pause"}),e.wasPaused=!0)}readyForStep(e=null){return e&&this.syncWorkers(e),this.streams.every(t=>!t.isWaitingForWorker())}update(e){if(this.readyForStep(e))for(const t of this.streams)t._stepStream(e)}_syncStreamWorker(e){this._syncStreamPlaybackMode(e);const t=Number(e.getResource("timeScale"))||1,n=Number(e.getResource("achievedTimeScale")),s=Math.max(1,n>0?Math.min(t,2*n):t),r=Math.max(this.baseHighWaterMark,Math.ceil(this.baseHighWaterMark*s)),o=Math.max(this.baseLowWaterMark,Math.ceil(this.baseLowWaterMark*s*.75));(r!==this.highWaterMark||o!==this.lowWaterMark)&&(this.highWaterMark=r,this.lowWaterMark=Math.min(r-1,o));const a=this.getQueueLength();this.worker&&(this.asapModeActive?this.fastModeActive&&(this.worker.postMessage({type:"set_fast_mode",enable:!1}),this.fastModeActive=!1):!this.fastModeActive&&a<this.lowWaterMark?(this.worker.postMessage({type:"set_fast_mode",enable:!0}),this.fastModeActive=!0):this.fastModeActive&&a>=Math.max(this.lowWaterMark,Math.floor(this.highWaterMark*.7))&&(this.worker.postMessage({type:"set_fast_mode",enable:!1}),this.fastModeActive=!1),a>this.highWaterMark&&!this.wasPaused?(this.worker.postMessage({type:"pause"}),this.wasPaused=!0):a<this.lowWaterMark&&this.wasPaused&&(this.worker.postMessage({type:"resume"}),this.wasPaused=!1))}_stepStream(e){for(this._ensureAxisMapping(e);this.commandHead<this._commands.length;){const t=this._commands[this.commandHead];if(t===void 0){this._compactCommands(!0);return}if(t.type==="Idle"){const n=ps(t);if(n===0){this._commands[this.commandHead]=void 0,this.commandHead+=1,this._idleExtraSteps+=1,this._compactCommands();continue}this._headIdleSteps+1<n?(this._headIdleSteps+=1,this._idleExtraSteps-=1):(this._commands[this.commandHead]=void 0,this.commandHead+=1,this._headIdleSteps=0,this._compactCommands()),this.commandStepPending=!0;return}if(this._commands[this.commandHead]=void 0,this.commandHead+=1,this.commandStepPending=!0,this._compactCommands(),t.type==="Frame"){if(Array.isArray(t.commands))for(const n of t.commands)this._processCommand(e,n,{recordHistory:this.recordHistory,emitEvents:!0});return}this._processCommand(e,t,{recordHistory:this.recordHistory,emitEvents:!0});return}this._compactCommands(!0)}consumeIdleRun(e){if(e<=0||this.extraStreams.length>0||this.worker||this.onWorkerDrained)return 0;for(;this.commandHead<this._commands.length;){const t=this._commands[this.commandHead];if(t===void 0)return this._compactCommands(!0),e;if(t.type!=="Idle")return 0;const n=ps(t);if(n===0){this._commands[this.commandHead]=void 0,this.commandHead+=1,this._idleExtraSteps+=1,this._compactCommands();continue}const s=n-this._headIdleSteps,r=Math.min(e,s);return r<s?(this._headIdleSteps+=r,this._idleExtraSteps-=r):(this._commands[this.commandHead]=void 0,this.commandHead+=1,this._headIdleSteps=0,this._idleExtraSteps-=s-1,this._compactCommands()),this.commandStepPending=!1,r}return this._compactCommands(!0),e}}const sl=new $e(0,0,1),mh=1e3,Ma=.1,go=[["body","touchAction","none"],["body","overflow","hidden"],["body","overscrollBehavior","none"],["documentElement","touchAction","none"],["documentElement","overscrollBehavior","none"]];function bf(i,{jointE:e,pathE:t,ptrE:n}){var l;const s=i.getComponent(e,Vt),r=i.getComponent(t,vn),o=(l=i.getComponent(n,st))==null?void 0:l.pos;if(!s||!r||!o)return;const a=s.attachmentPointA_world.distanceTo(o),c=mh*Math.max(Ma,a);r.stiffnessPerUnitLength=c,r.compliancePerUnitLength=1/c}function bc(i,e,t){var a,c,l,d,u,h,f;const n=e.getResource("renderSystem"),s=(a=n==null?void 0:n.getViewPlaneMetrics)==null?void 0:a.call(n,t);if(s&&Number.isFinite(s.worldUnitsPerPixel)&&s.worldUnitsPerPixel>0)return{right:new $e(((c=s.right)==null?void 0:c.x)??1,((l=s.right)==null?void 0:l.y)??0,((d=s.right)==null?void 0:d.z)??0),up:new $e(((u=s.up)==null?void 0:u.x)??0,((h=s.up)==null?void 0:h.y)??1,((f=s.up)==null?void 0:f.z)??0),worldUnitsPerPixel:s.worldUnitsPerPixel,target:s.target};const r=e.getResource("simHeight"),o=i&&Number.isFinite(r)&&r>0?i.height/r:0;return{right:new $e(1,0,0),up:new $e(0,1,0),worldUnitsPerPixel:o>0&&t>0?1/(o*t):0}}function gh(i,e,t){var s;const n=(s=i==null?void 0:i.getBoundingClientRect)==null?void 0:s.call(i);return!n||n.width<=0||n.height<=0?null:{x:(e-n.left)*(i.width/n.width),y:(t-n.top)*(i.height/n.height)}}function _h(i,e,t,n,s,r,o,a=t){const c=(u,h,f)=>{const g=bc(i,e,f),_=g.worldUnitsPerPixel>0?gh(i,u,h):null;return _?g.right.clone().scale((_.x-i.width/2)*g.worldUnitsPerPixel).add(g.up.clone().scale((i.height/2-_.y)*g.worldUnitsPerPixel)):null},l=c(n,s,t),d=c(r,o,a);return l&&d?l.subtract(d):null}function js(i,e,t){if(!(t==null||typeof(i==null?void 0:i[e])!="function"))try{i[e](t)}catch{}}class Ec{constructor(e,t,n){fo(this,"runInPause",!0);this.canvas=e,this.world=t,this.pauseBtn=n,this.grabSpring=null,this.scaleMultiplier=1,this.viewOffsetX=0,this.viewOffsetY=0,this.viewOffsetZ=0,this.interactionMode="select",this.isPanning=!1,this.panPointerId=null,this.panLastX=0,this.panLastY=0,this.isOrbiting=!1,this.orbitPointerId=null,this.orbitLastX=0,this.orbitLastY=0,this.onViewChange=null,this.grabPlanePoint=null,this.grabPlaneNormal=null,this.touchActionBeforeGrab=null,this.activeGrabPointerId=null,this.scrollBlockerAttached=!1,this.activePointers=new Map,this.pinchActive=!1,this.pinchLastDistance=0,this.pinchLastCenterX=0,this.pinchLastCenterY=0,this.globalTouchOverrides=null,this.canvas.setAttribute("tabindex","0"),this.canvas.style.outline="none",this.canvas.style.touchAction="none",this.preventScrollDuringGrab=s=>{this.activeGrabPointerId!==null&&s.cancelable&&s.preventDefault()},document.addEventListener("pointerdown",s=>this.handlePointerDown(s)),document.addEventListener("pointerup",s=>this.handlePointerUp(s)),document.addEventListener("pointercancel",s=>this.handlePointerCancel(s)),document.addEventListener("pointermove",s=>this.handlePointerMove(s))}getRenderSystem(){return this.world.getResource("renderSystem")||null}setInteractionMode(e){this.interactionMode=e==="pan"?"pan":"select",this.interactionMode!=="pan"?this.cancelPan():this.cancelOrbit()}setViewTransform({scaleMultiplier:e,offsetX:t,offsetY:n,offsetZ:s}){typeof e=="number"&&(this.scaleMultiplier=e),typeof t=="number"&&(this.viewOffsetX=t),typeof n=="number"&&(this.viewOffsetY=n),typeof s=="number"&&(this.viewOffsetZ=s)}setViewChangeListener(e){this.onViewChange=typeof e=="function"?e:null}getViewPlaneMetrics(e=this.scaleMultiplier){return bc(this.canvas,this.world,e)}computeViewPlaneShift(e,t,n,s,r=this.scaleMultiplier){return _h(this.canvas,this.world,this.scaleMultiplier,e,t,n,s,r)}projectClientToSim(e,t){var o,a;const n=(a=(o=this.getRenderSystem())==null?void 0:o.projectClientToSim)==null?void 0:a.call(o,e,t);if(n&&Number.isFinite(n.x)&&Number.isFinite(n.y))return{x:n.x,y:n.y};const s=gh(this.canvas,e,t);if(!s)return{x:Number.NaN,y:Number.NaN};const r=this.canvas.height/this.world.getResource("simHeight")*this.scaleMultiplier;return{x:(s.x-this.canvas.width/2)/r+this.viewOffsetX,y:(this.canvas.height/2-s.y)/r+this.viewOffsetY}}getCameraPlaneNormal(){var t,n;const e=(n=(t=this.getRenderSystem())==null?void 0:t.getCameraPlaneNormal)==null?void 0:n.call(t);return e&&Number.isFinite(e.x)&&Number.isFinite(e.y)&&Number.isFinite(e.z)?new $e(e.x,e.y,e.z):sl.clone()}projectClientToPlane(e,t,n,s=null){var a,c;const r=(c=(a=this.getRenderSystem())==null?void 0:a.projectClientToPlane)==null?void 0:c.call(a,e,t,n,s);if(r&&Number.isFinite(r.x)&&Number.isFinite(r.y)&&Number.isFinite(r.z))return new $e(r.x,r.y,r.z);const o=this.projectClientToSim(e,t);return o?new $e(o.x,o.y,Number.isFinite(n==null?void 0:n.z)?n.z:0):null}reset(){if(this.isPanning=!1,this.panPointerId=null,this.isOrbiting=!1,this.orbitPointerId=null,this.orbitLastX=0,this.orbitLastY=0,this.activeGrabPointerId=null,this.setTouchScrollBlockActive(!1),this.activePointers.clear(),this.endPinch(),this.touchActionBeforeGrab!==null&&(this.canvas.style.touchAction=this.touchActionBeforeGrab,this.touchActionBeforeGrab=null),this.grabPlanePoint=null,this.grabPlaneNormal=null,this.grabSpring){const{ptrE:e,jointE:t,pathE:n}=this.grabSpring;this.world.destroyEntity(n),this.world.destroyEntity(t),this.world.destroyEntity(e),this.grabSpring=null}}setTouchScrollBlockActive(e){typeof window>"u"||!("ontouchstart"in window)||(e?(this.scrollBlockerAttached||(document.addEventListener("touchmove",this.preventScrollDuringGrab,{passive:!1,capture:!0}),this.scrollBlockerAttached=!0),this.applyGlobalTouchOverrides(!0)):(this.scrollBlockerAttached&&(document.removeEventListener("touchmove",this.preventScrollDuringGrab,{passive:!1,capture:!0}),this.scrollBlockerAttached=!1),this.globalTouchOverrides&&this.applyGlobalTouchOverrides(!1)))}applyGlobalTouchOverrides(e){if(!(typeof document>"u"||!document.documentElement||!document.body)){if(e){this.globalTouchOverrides||(this.globalTouchOverrides=go.map(([t,n])=>document[t].style[n]));for(const[t,n,s]of go)(n!=="overscrollBehavior"||document[t].style[n]!==void 0)&&(document[t].style[n]=s);return}this.globalTouchOverrides&&(go.forEach(([t,n],s)=>{(n!=="overscrollBehavior"||document[t].style[n]!==void 0)&&(document[t].style[n]=this.globalTouchOverrides[s])}),this.globalTouchOverrides=null)}}cancelPan(){this.isPanning&&(js(this.canvas,"releasePointerCapture",this.panPointerId),this.isPanning=!1,this.panPointerId=null)}cancelOrbit(){this.isOrbiting&&(js(this.canvas,"releasePointerCapture",this.orbitPointerId),this.isOrbiting=!1,this.orbitPointerId=null)}computePinchMetrics(){if(this.activePointers.size<2)return null;const[e,t]=this.activePointers.values(),n=e&&t?Math.hypot(e.x-t.x,e.y-t.y):0;return n>0?{distance:n,centerX:(e.x+t.x)*.5,centerY:(e.y+t.y)*.5}:null}beginPinch(){if(this.pinchActive)return;const e=this.computePinchMetrics();e&&(this.cancelPan(),this.cancelOrbit(),this.releaseGrabSpring(),this.pinchActive=!0,this.pinchLastDistance=e.distance,this.pinchLastCenterX=e.centerX,this.pinchLastCenterY=e.centerY)}updatePinchGesture(){const e=this.pinchActive?this.computePinchMetrics():null;if(!e)return;const{distance:t,centerX:n,centerY:s}=e,r=this.pinchLastDistance>0?t/this.pinchLastDistance:0;if(Number.isFinite(r)&&r>0){const o=this.scaleMultiplier*r,a=this.computeViewPlaneShift(this.pinchLastCenterX,this.pinchLastCenterY,n,s,o);a&&(this.scaleMultiplier=o,this.viewOffsetX+=a.x,this.viewOffsetY+=a.y,this.viewOffsetZ+=a.z,this.emitViewChange({gesture:"pinch"}))}this.pinchLastDistance=t,this.pinchLastCenterX=n,this.pinchLastCenterY=s}endPinch(){this.pinchActive=!1,this.pinchLastDistance=0,this.pinchLastCenterX=0,this.pinchLastCenterY=0}emitViewChange(e){var t;(t=this.onViewChange)==null||t.call(this,{scale:this.scaleMultiplier,offsetX:this.viewOffsetX,offsetY:this.viewOffsetY,offsetZ:this.viewOffsetZ},e)}releaseGrabSpring(){if(!this.grabSpring)return;const{ptrE:e,jointE:t,pathE:n,ballE:s}=this.grabSpring,r=this.world.getComponent(s,st),o=this.world.getComponent(s,Zi),a=this.world.getComponent(s,Sc),c=this.world.getResource("dt");o&&r&&a&&c>1e-9?o.vel.set(r.pos.clone().subtract(a.pos).scale(1/c)):o&&o.vel.set(new $e(0,0,0)),this.world.destroyEntity(n),this.world.destroyEntity(t),this.world.destroyEntity(e),this.grabSpring=null,this.grabPlanePoint=null,this.grabPlaneNormal=null,this.world.setResource("grabbedBall",null),this.touchActionBeforeGrab!==null&&this.interactionMode!=="pan"&&(this.canvas.style.touchAction=this.touchActionBeforeGrab,this.touchActionBeforeGrab=null)}endTouchInteraction(e){!((e==null?void 0:e.pointerType)==="touch"||(e==null?void 0:e.pointerType)==="pen")||this.activeGrabPointerId===null||e.pointerType==="touch"&&this.activePointers.size>0||e.pointerType!=="touch"&&this.activeGrabPointerId!==e.pointerId||(this.activeGrabPointerId=null,this.setTouchScrollBlockActive(!1))}handlePointerDown(e){var S,y,A,T;if(e.target!==this.canvas)return;const t=e.pointerType==="mouse"&&e.button===1;if(e.pointerType==="mouse"&&e.button!==0&&!t)return;e.preventDefault(),js(this.canvas,"setPointerCapture",e.pointerId),e.pointerType==="touch"&&(this.activePointers.set(e.pointerId,{x:e.clientX,y:e.clientY}),this.activePointers.size>=2&&this.beginPinch());const n=e.pointerType==="touch"||e.pointerType==="pen";if(n&&this.interactionMode!=="pan"&&(this.activeGrabPointerId===null&&(this.activeGrabPointerId=e.pointerId),this.setTouchScrollBlockActive(!0)),this.pinchActive)return;if(this.interactionMode==="pan"||t){this.isPanning=!0,this.panPointerId=e.pointerId,this.panLastX=e.clientX,this.panLastY=e.clientY;return}const s=!!((S=this.getRenderSystem())!=null&&S.measureEnabled)&&(e.pointerType==="mouse"&&e.button===0||n),{x:r,y:o}=this.projectClientToSim(e.clientX,e.clientY),a=this.getCameraPlaneNormal(),c=(n?1.5:1)*(96/2.54)/(this.canvas.height/this.world.getResource("simHeight")*this.scaleMultiplier);let l=null,d=1/0,u=null;for(const C of this.world.query([ts,st,zt])){const I=(y=this.world.getComponent(C,st))==null?void 0:y.pos,x=(A=this.world.getComponent(C,zt))==null?void 0:A.radius;if(!I||!Number.isFinite(x))continue;const v=this.projectClientToPlane(e.clientX,e.clientY,I,a);if(!v)continue;const b=(v.x-I.x)**2+(v.y-I.y)**2+(v.z-I.z)**2,P=x+c;b<=P*P&&b<d&&(l=C,d=b,u=v)}if((l===null||s)&&(e.pointerType==="mouse"&&e.button===0||n&&(e.pointerType!=="touch"||this.activePointers.size===1))&&typeof((T=this.getRenderSystem())==null?void 0:T.rotateOrbitByPixels)=="function"){this.isOrbiting=!0,this.orbitPointerId=e.pointerId,this.orbitLastX=e.clientX,this.orbitLastY=e.clientY;return}if(s||l===null)return;n&&this.touchActionBeforeGrab===null&&(this.touchActionBeforeGrab=this.canvas.style.touchAction,this.canvas.style.touchAction="none");const f=this.world.getComponent(l,st).pos.clone(),g=u?u.clone():new $e(r,o,f.z);this.grabPlanePoint=f.clone(),this.grabPlaneNormal=a.clone();const _=this.world.createEntity();this.world.addComponent(_,new st(g.x,g.y,g.z)),this.world.addComponent(_,new In(g.x,g.y,g.z,null,sl));const m=this.world.createEntity();this.world.addComponent(m,Vt.fromWorld(l,_,Ma,f,g)),this.world.addComponent(m,new Ot("line","#888888"));const p=this.world.createEntity();this.world.addComponent(p,new vn(this.world,[m],["attachment","attachment"],[!0,!0],mh*Ma)),this.grabSpring={ptrE:_,jointE:m,pathE:p,ballE:l},this.world.setResource("grabbedBall",l);const E=this.world.getResource("pauseState");E!=null&&E.paused&&this.pauseBtn&&!this.pauseBtn.disabled&&typeof this.pauseBtn.click=="function"?this.pauseBtn.click():E&&(E.paused=!1),this.pauseBtn&&(this.pauseBtn.textContent="Pause")}handlePointerUp(e){const t=this.isPanning&&this.panPointerId===e.pointerId,n=this.isOrbiting&&this.orbitPointerId===e.pointerId;if(e.pointerType==="touch"&&(this.activePointers.delete(e.pointerId),this.activePointers.size<2&&this.endPinch()),t){e.preventDefault(),this.emitViewChange({forceRedraw:!0}),this.cancelPan(),this.endTouchInteraction(e);return}if(n){e.preventDefault(),this.cancelOrbit(),this.endTouchInteraction(e);return}js(this.canvas,"releasePointerCapture",e.pointerId),e.target===this.canvas&&(e.preventDefault(),this.releaseGrabSpring()),this.endTouchInteraction(e)}handlePointerCancel(e){this.handlePointerUp(e)}update(e,t){this.grabSpring&&bf(e,this.grabSpring)}handlePointerMove(e){var s,r,o,a;if(e.pointerType==="touch"&&this.activePointers.has(e.pointerId)&&this.activePointers.set(e.pointerId,{x:e.clientX,y:e.clientY}),this.pinchActive){e.preventDefault(),this.updatePinchGesture();return}if(this.isPanning&&this.panPointerId===e.pointerId){e.preventDefault();const c=this.computeViewPlaneShift(this.panLastX,this.panLastY,e.clientX,e.clientY);if(!c)return;this.panLastX=e.clientX,this.panLastY=e.clientY,this.viewOffsetX+=c.x,this.viewOffsetY+=c.y,this.viewOffsetZ+=c.z,this.emitViewChange();return}if(this.isOrbiting&&this.orbitPointerId===e.pointerId){e.preventDefault(),(r=(s=this.getRenderSystem())==null?void 0:s.rotateOrbitByPixels)==null||r.call(s,e.clientX-this.orbitLastX,e.clientY-this.orbitLastY),this.orbitLastX=e.clientX,this.orbitLastY=e.clientY;return}if(e.target!==this.canvas||this.interactionMode==="pan"||this.grabSpring===null)return;e.preventDefault();const n=(this.grabPlanePoint&&this.grabPlaneNormal?this.projectClientToPlane(e.clientX,e.clientY,this.grabPlanePoint,this.grabPlaneNormal):null)??(()=>{var d;const{x:c,y:l}=this.projectClientToSim(e.clientX,e.clientY);return new $e(c,l,((d=this.grabPlanePoint)==null?void 0:d.z)??0)})();(a=(o=this.world.getComponent(this.grabSpring.ptrE,st))==null?void 0:o.pos)==null||a.set(n)}}const Ef="/hp-sim5/assets/klipperMcuCommandPlayer-DsUnrZG6.js",Tf="/hp-sim5/assets/rrfCanPlayer-Cf7kBEWz.js",Af="/hp-sim5/assets/simulationClock-BP59FoYl.js";function Cf(i,e){const t=new Worker(Af,{type:"module"});let n=!1;const s=()=>{n=!0,t.terminate()};return t.onerror=e,t.onmessage=()=>{if(n)return;const r=performance.now();try{i(r)}catch(o){e(o);return}n||t.postMessage(Math.max(0,16-(performance.now()-r)))},t.postMessage(0),s}function Rf({state:i,getDtSec:e=null,getRemoteSystem:t,onWorkerDrained:n=()=>{},onWorkerError:s=()=>{},WorkerCtor:r=globalThis.Worker}={}){let o=null,a=[];function c(){const S=Number(e==null?void 0:e());if(Number.isFinite(S)&&S>0)return S;const y=Number(i==null?void 0:i.simDtSec);return Number.isFinite(y)&&y>0?y:null}function l(S){if(!S)return;const y=c();y!=null&&S.postMessage({type:"set_dt",dt:y}),S.postMessage({type:"set_speed_scale",value:i.currentTimeScale})}function d(S){var y;return((y=t())==null?void 0:y.streams.find(A=>A.worker===S))??null}function u(S,y,A){if(!(A!=null&&A.data))return;const T=d(S);if(A.data.type==="done"){T==null||T.finishWorker(()=>{var I;console.log(`hp-sim-3d: ${y} playback finished.`),(I=t())!=null&&I.isDrained()&&n(S)});return}if(A.data.type==="error"){console.error("hp-sim-3d: Worker reported an error:",A.data.message),T&&(T.worker=null,s(S,A.data.message));return}const C=Sf(A.data);C&&(T==null||T.addCommand(C))}function h(S,y){const A=new r(S,{type:"module"});return A.onerror=T=>{console.error(`hp-sim-3d: ${y} worker failed.`,T);const C=d(A);C&&(C.worker=null,s(A,T))},A.onmessageerror=T=>{console.error(`hp-sim-3d: ${y} worker message decode failed.`,T)},A.onmessage=T=>u(A,y,T),l(A),A}function f(){return o||(o=h(Ef,"Klipper")),o}function g(S){for(;a.length<S;)a.push(h(Tf,"RRF"));return a.slice(0,S)}function _(S=[]){for(const y of[o,...a])y&&!S.includes(y)&&y.postMessage({type:"pause"})}function m(S=[]){const y=t();y&&(y.setStreams(S.length>0?S.map(A=>A.machineIds):[null]),y.streams.forEach((A,T)=>{const C=S[T],I=(C==null?void 0:C.worker)??null;A.clearPlaybackState(),A.worker=I,A.waitForWorker=!!(I&&(C==null?void 0:C.waitForWorker)!==!1)}))}function p(){_(),m();for(const[S,y]of[["Klipper",o],...a.map(A=>["RRF",A])])try{y==null||y.terminate()}catch(A){console.warn(`hp-sim-3d: unable to terminate ${S} worker cleanly.`,A)}o=null,a=[]}function E(S){var A;const y=Number.isFinite(S)&&S>0?S:1;for(const T of[o,...a])(A=T==null?void 0:T.postMessage)==null||A.call(T,{type:"set_speed_scale",value:y})}return{ensureKlipperMcuCommandPlayerWorker:f,ensureRrfWorkers:g,stopInactiveWorkers:_,resetRemoteQueue:m,stopAndClearWorkers:p,applyTimeScale:E,getSimDtSec:c}}const wf=30,Pf=.25,Lf=10,If=28,Df=63,rl=12,Nf=100,ol=10,Uf=.7,Ff="simulationPlayback",al=(i,e)=>Number.isFinite(i)&&i>0?i:e,Of=i=>i==null?null:Number.isFinite(i)?Math.max(1,Math.floor(i)):Number.POSITIVE_INFINITY;function Bf(i,e,t={}){const n=document.getElementById("pauseBtn"),s=document.getElementById("resetBtn"),r=document.getElementById("stepBtn"),o=document.getElementById("dt"),a=document.getElementById("speed"),{initialTimeScale:c=1,onTimeScaleChange:l,startClock:d=Cf}=t;let u=al(c,1);i.setResource("timeScale",u);let h=0,f=0,g=!1,_=0,m=0,p=0,E=0,S=null,y=!1,A=!1,T="linear",C=null,I=1,x=null,v=1,b=null,P=null,N=null,k=null,K=0,Q=null,J=null;const z=()=>T!=="asap"||!!(C!=null&&C()),F=()=>i.getResource("pauseState"),w=()=>i.getResource("renderSystem")||null,V=()=>{var W;return!((W=F())!=null&&W.paused)||g},ee=()=>(J&&i.systems.includes(J)||(J=i.systems.find(W=>W instanceof Vs)||null),J),se=(W,$)=>{const oe=i.getResource("performanceMonitor");return oe!=null&&oe.enabled&&typeof oe.measureBlock=="function"?oe.measureBlock(W,$):$()},X=()=>{const W=F();n&&W&&(n.textContent=W.paused?A?"Resume":"Start":"Pause")},te=()=>{i.setResource(Ff,{mode:T,renderEveryNth:v})},fe=()=>{const W=x??I,$=Number.isFinite(W)?Math.max(1,Math.floor(W)):Number.POSITIVE_INFINITY;v!==$&&(v=$,m=0),te()},le=()=>{var W,$;P==null||P(),P=null,($=(W=w())==null?void 0:W.clearAnimationLoop)==null||$.call(W),b!=null&&(cancelAnimationFrame(b),b=null),N!=null&&(clearTimeout(N),N=null),k!=null&&(clearTimeout(k),k=null),K+=1},_e=()=>{const W=w();document.hidden||!W||W.drawingSuspended||(typeof W.requestRender=="function"?se("RenderSystem3D.requestRender",()=>W.requestRender(i)):se("RenderSystem3D.update",()=>{var $;return($=W.update)==null?void 0:$.call(W,i,0)}))},Te=()=>{k==null&&(k=setTimeout(()=>{k=null,X(),V()?M():Te()},Nf))},Se=()=>{_e(),Te()},Ie=()=>{var $;const W=w();if(document.hidden){($=W==null?void 0:W.samplePositionTrace)==null||$.call(W,i);return}!W||W.drawingSuspended||v===Number.POSITIVE_INFINITY||(m+=1,!(v>1&&m<v)&&(m=0,se("RenderSystem3D.update",()=>{var oe;return(oe=W.update)==null?void 0:oe.call(W,i,0)})))},je=W=>{a&&(a.textContent=`${W} / ${y?"Max":`${+u.toPrecision(3)}x`}`)},ze=W=>{y!==W&&(y=W,l==null||l(u))},O=()=>{if(!a)return;if(!A||p<=0){je("–");return}const W=performance.now(),$=(W-p)/1e3;$>=1&&(S=E/$,i.setResource("achievedTimeScale",S),ze(S<Uf*u),je(`${S.toFixed(1)}x`),p=W,E=0)},ut=W=>{var xe;const $=i.getResource("sceneGeneration");let oe=i.getResource("researchClock");(!oe||oe.generation!==$)&&(oe={generation:$,step:0,time:0}),i.update(W),oe.step+=1,oe.time+=W,i.setResource("researchClock",oe),(xe=ee())==null||xe.afterPhysicsStep()},He=async W=>{var oe,xe,be;if(!Number.isInteger(W)||W<1||W>1e4)throw new Error("steps must be in [1, 10000]");if(!((oe=F())!=null&&oe.paused))throw new Error("Pause before bounded stepping");if((xe=ee())!=null&&xe.hasMotionProducer())throw new Error("Finish the active worker before bounded stepping");le(),g=!1;let $=0;try{for(;$<W;){const me=i.getResource("flightRecorder");if((me==null?void 0:me.readyForStep())===!1){const G=performance.now()+5e3;for(;me.readyForStep()===!1;){if(performance.now()>G)throw new Error("Flight recorder did not acknowledge samples");await new Promise(Ee=>setTimeout(Ee,5))}}const Le=F();if(!(Le!=null&&Le.paused)||(be=ee())!=null&&be.hasMotionProducer())throw new Error(`Human intervention stopped bounded stepping after ${$} steps`);Le.paused=!1;try{ut(i.getResource("dt"))}finally{Le.paused=!0}$+=1}return{steps_executed:$}}finally{le(),F()&&(F().paused=!0),Se()}},Xe=()=>{var oe,xe;const W=((oe=i.getResource("flightRecorder"))==null?void 0:oe.readyForStep())!==!1,$=((xe=ee())==null?void 0:xe.readyForStep(i))!==!1;return W&&$},Ce=()=>{X();const W=i.getResource("dt");return o&&o.textContent==="N/A"&&(o.textContent=`${(W*1e3).toFixed(2)}ms`),{dt:W,pauseState:F()}},qe=W=>{const{dt:$,pauseState:oe}=Ce();if(!oe)return;h===0&&(h=W);const xe=u*(W-h)/1e3;let be=0;if(xe>=$){h=W,f=Math.min(f+xe,Math.max($,u*Pf));const me=performance.now()+wf;let Le=0;for(;f>=$;){if(oe.paused&&!g){f=0;break}if(!Xe()||Le++>0&&performance.now()>=me)break;if(g&&(oe.paused=!1),ut($),be+=$,g){oe.paused=!0,g=!1;break}if(oe.paused){f=0;break}f-=$}}E+=be,++_%ol===0&&O()},q=()=>{var me;const{dt:W,pauseState:$}=Ce();if(!$)return Ie(),rl;let oe=0;const xe=performance.now()+If,be=typeof((me=navigator==null?void 0:navigator.scheduling)==null?void 0:me.isInputPending)=="function"?()=>navigator.scheduling.isInputPending():null;for(;!($.paused&&!g||z());){if(!Xe()){if(oe>0)break;return 0}if(g&&($.paused=!1),ut(W),E+=W,oe+=1,g){$.paused=!0,g=!1;break}if(z()||$.paused||performance.now()>=xe||be&&(oe&Df)===0&&be())break}return++_%ol===0&&O(),Ie(),z()?null:$.paused&&!g?rl:0},ae=W=>{const $=me=>{qe(me),W===K&&(Ie(),V()||(le(),Se()))},oe=me=>{W===K&&(console.error("hp-sim-3d: simulation step failed.",me),pe())};P=d(me=>{W===K&&document.hidden&&$(me)},oe);const xe=()=>{if(W!==K)return;try{$(performance.now())}catch(Le){oe(Le);return}if(W!==K)return;const me=w();!me||typeof me.setAnimationLoop=="function"||(b=requestAnimationFrame(xe))},be=w();typeof(be==null?void 0:be.setAnimationLoop)=="function"?be.setAnimationLoop(xe):b=requestAnimationFrame(xe)},ve=new MessageChannel,L=W=>{const $=()=>{if(N=null,W!==K)return;let oe;try{oe=q()}catch(xe){Q=xe,le(),Se();return}if(W===K){if(!V()){le(),Se();return}oe!=null&&(oe>0?N=setTimeout($,oe):ve.port2.postMessage(W))}};ve.port1.onmessage=oe=>{oe.data===W&&$()},$()},M=()=>{if(!V()){Se();return}T==="asap"?L(K):ae(K)},Y=({autoPause:W=!0}={})=>{var oe,xe;(oe=ee())==null||oe.streams.forEach(be=>be.cancelWorkerDrain()),e(),i.setResource("researchClock",{generation:i.getResource("sceneGeneration"),step:0,time:0});for(const be of i.systems)be instanceof Ec&&((xe=be.reset)==null||xe.call(be));h=W?0:performance.now(),p=h,A=!W,f=0,_=0,m=0,E=0,g=!1,ze(!1),je("–");const $=F();$&&($.paused=W),X(),le(),V()?M():Se()},D=W=>{const $=Of(W);x!==$&&(x=$,m=0,fe())},H=W=>{const $=al(W,u);if(Math.abs($-u)<1e-6)return;u=$,y=!1,i.setResource("timeScale",u),h=0,f=0,_=0,m=0,E=0,je("–");const oe=F();p=oe&&!oe.paused?performance.now():0,l==null||l(u)},U=(W,{until:$=null}={})=>{var xe;Q=null,C=W?$:null;const oe=W?"asap":"linear";oe!==T&&(T=oe,I=W?Lf:1,h=0,f=0,m=0,fe(),le(),te(),(xe=ee())==null||xe.syncPlaybackMode(i),M())},re=()=>{const W=Q;return Q=null,W},ce=()=>{const W=F();W!=null&&W.paused&&(W.paused=!1,p=performance.now(),h=p,E=0,A=!0,X(),le(),M())},pe=()=>{const W=F();!W||W.paused||(W.paused=!0,X(),le(),Se())};return n==null||n.addEventListener("click",W=>{W.preventDefault();const $=F();$&&($.paused?ce():pe())}),s==null||s.addEventListener("click",W=>{W.preventDefault(),Y({autoPause:!0})}),r==null||r.addEventListener("click",W=>{var $;W.preventDefault(),($=F())!=null&&$.paused&&(g=!0,le(),M())}),document.addEventListener("visibilitychange",()=>{!document.hidden&&!V()&&_e()}),fe(),Y({autoPause:!1}),l==null||l(u),{reset:Y,setTimeScale:H,getTimeScale:()=>u,isAtMaxSpeed:()=>y,getAchievedTimeScale:()=>S,setRenderEveryNth:D,setAsapPlayback:U,takeAsapError:re,resume:ce,pause:pe,advanceFixedSteps:He}}function kf({onError:i=console.error}={}){let e=Promise.resolve();function t(n){const s=e.then(()=>n());return e=s.catch(r=>{i("hp-sim-3d: scene change task failed",r)}),s}return{enqueueSceneChange:t}}function zf({world:i,state:e,runGameImpl:t=Bf}={}){let n=null;function s(u){const h=Number.isFinite(u)&&u>0?u:1;e.currentTimeScale=h,n==null||n(h)}function r(u,{onTimeScaleChange:h=null}={}){return e.gameControls||(n=h,e.gameControls=t(i,u,{initialTimeScale:e.currentTimeScale,onTimeScaleChange:s})),e.gameControls}function o(u={}){return e.gameControls&&typeof e.gameControls.reset=="function"?(e.gameControls.reset(u),!0):!1}function a(){if(e.gameControls&&typeof e.gameControls.resume=="function"){e.gameControls.resume();return}const u=i.getResource("pauseState");u&&u.paused&&(u.paused=!1)}function c(u){const h=Number.isFinite(u)&&u>0?u:1;return e.gameControls&&typeof e.gameControls.setTimeScale=="function"?(e.gameControls.setTimeScale(h),typeof e.gameControls.getTimeScale=="function"?e.gameControls.getTimeScale():h):(s(h),h)}function l(){return e.gameControls&&typeof e.gameControls.getTimeScale=="function"?e.gameControls.getTimeScale():e.currentTimeScale}function d(u){e.stageReady=!!u}return{start:r,reset:o,resume:a,setTimeScale:c,getTimeScale:l,setStageReady:d,getGameControls:()=>e.gameControls,isStageReady:()=>!!e.stageReady,setRenderEveryNth(u){var h,f;(f=(h=e.gameControls)==null?void 0:h.setRenderEveryNth)==null||f.call(h,u)},setAsapPlayback(u,h){var f,g;(g=(f=e.gameControls)==null?void 0:f.setAsapPlayback)==null||g.call(f,u,h)},takeAsapError(){var u,h;return((h=(u=e.gameControls)==null?void 0:u.takeAsapError)==null?void 0:h.call(u))??null}}}function Tc(i,e,{override:t=!0}={}){if(!Number.isInteger(e)||e<1||e>16)throw new RangeError("physicsSubsteps must be an integer from 1 to 16");return t&&i.setResource("physicsSubstepsOverride",e),i.setResource("physicsSubsteps",e),e}const Hf=Object.freeze([ph]);function yh(i,e){if(i==null||typeof i.setResource!="function")return;const t=e===!0;for(const n of Hf)i.setResource(n,t)}function Gf(i,e){if(!Number.isFinite(e)||e<=0)throw new RangeError("motorStrength must be a positive number");i.setResource("motorStrength",e),vh(i)}function vh(i){const e=i.getResource("motorStrength");for(const t of i.query([xt])){const n=i.getComponent(t,xt);n.machineHoldingTorque??(n.machineHoldingTorque=n.holdingTorque),n.holdingTorque=e*n.machineHoldingTorque}}function Vf(i){const e=i.query([xt]).map(r=>i.getComponent(r,xt).holdingTorque);if(!e.length)return"— Nm";const t=Math.min(...e),n=Math.max(...e),s=r=>Number(r.toPrecision(3)).toString();return`${t===n?s(t):`${s(t)}–${s(n)}`} Nm`}const Wf=Object.freeze(["enableLayering","layeringFrictionEffectiveRadius","layeringRenderWraps"]);function xh(i,e){if(i==null||typeof i.setResource!="function")return;const t=e===!0;for(const n of Wf)i.setResource(n,t)}const Xr=Object.freeze({classic:{label:"Classic",backdrop:"#1b2b3c",floor:"#22344a",line:null,slack:"#ff9f43",frame:null,rotor:null,rotorBack:"#2a3542",eyelet:"#c7cbe0",axes:["#ddddff","#ddddff","#ddddff"],axesOpacity:.18,printPalette:"dark",printShading:0},graphite:{label:"Graphite",backdrop:"#2d3135",floor:"#35383d",line:"#daa0a0",slack:"#dfb274",frame:"#c4c8ce",frameTint:.25,rotor:"#c3c7cc",rotorBack:"#3a3f47",eyelet:"#dfe2e6",axes:["#cd776c","#69b27a","#779bc9"],axesOpacity:.55,printPalette:"dark",printShading:1},hangprinter:{label:"hangprinter.org",backdrop:"#e2e3db",floor:"#d3d4ca",line:"#c44532",slack:"#884e12",frame:"#71736a",frameTint:.2,rotor:"#8a8c81",rotorBack:"#41433d",eyelet:"#484a43",axes:["#bf4534","#41790f","#456e9e"],axesOpacity:.65,printPalette:"light",printShading:.8},daylight:{label:"Daylight",backdrop:"#f3f0df",floor:"#e9e5d2",line:"#8b4963",slack:"#9b650d",frame:"#687b83",frameTint:.15,rotor:"#80918b",rotorBack:"#35464b",eyelet:"#5b6e75",axes:["#b44c42","#52733d","#426f9d"],axesOpacity:.7,printPalette:"light",printShading:.65},contrast:{label:"High Contrast",backdrop:"#101419",floor:"#192129",line:"#f4f1de",slack:"#f2c76b",frame:"#83d6cf",frameTint:0,rotor:"#f4f1de",rotorBack:"#374854",eyelet:"#c5dedb",axes:["#ff8c82","#a4d88b","#91bfff"],axesOpacity:.8,printPalette:"dark",printShading:.15},"tokyo-night":{label:"Tokyo Night",backdrop:"#1a1b26",floor:"#24283b",line:"#7dcfff",slack:"#e0af68",frame:"#a9b1d6",frameTint:.15,rotor:"#bb9af7",rotorBack:"#414868",eyelet:"#c0caf5",axes:["#f7768e","#9ece6a","#7aa2f7"],axesOpacity:.65,printPalette:"dark",printShading:.8},gruvbox:{label:"Gruvbox",backdrop:"#282828",floor:"#32302f",line:"#ebdbb2",slack:"#fe8019",frame:"#a89984",frameTint:.15,rotor:"#83a598",rotorBack:"#504945",eyelet:"#d5c4a1",axes:["#fb4934","#b8bb26","#83a598"],axesOpacity:.65,printPalette:"dark",printShading:.8},nord:{label:"Nord",backdrop:"#2e3440",floor:"#3b4252",line:"#88c0d0",slack:"#ebcb8b",frame:"#d8dee9",frameTint:.15,rotor:"#81a1c1",rotorBack:"#434c5e",eyelet:"#eceff4",axes:["#bf616a","#a3be8c","#81a1c1"],axesOpacity:.7,printPalette:"dark",printShading:.8}}),Us="graphite";function Sh(i){return Xr[i]??Xr[Us]}const Mh="hp-sim-3d.colorTheme";function Xf(){var i;try{return((i=globalThis.localStorage)==null?void 0:i.getItem(Mh))??null}catch{return null}}function qf(i){var e;try{(e=globalThis.localStorage)==null||e.setItem(Mh,i)}catch{}}function Yf({world:i,state:e,toggles:t={},onColorThemeChanged:n=null,onLineLayeringChanged:s=null,canChangeLineLayering:r=()=>!0}){e&&(e.lineLayeringEnabled=t.lineLayeringToggle?!!t.lineLayeringToggle.checked:!0,e.closedLoopMotorsEnabled=t.closedLoopMotorsToggle?!!t.closedLoopMotorsToggle.checked:!1,e.showConstraintForces=t.showForcesToggle?!!t.showForcesToggle.checked:!1);function o(_,{fromToggle:m=!1}={}){const p=!!_;e&&(e.showConstraintForces=p),i.setResource("showConstraintForces",p),!m&&t.showForcesToggle&&(t.showForcesToggle.checked=p);const E=i.getResource("renderSystem");E&&typeof E.requestRender=="function"&&E.requestRender(i)}function a(_){var p,E,S;const m=Object.hasOwn(Xr,_)?_:Us;i.setResource("colorTheme",m),n==null||n(),(p=globalThis.document)!=null&&p.documentElement&&(globalThis.document.documentElement.dataset.theme=m),t.colorThemeSelect&&(t.colorThemeSelect.value=m),(S=(E=i.getResource("renderSystem"))==null?void 0:E.requestRender)==null||S.call(E,i)}function c(_){var m,p;i.setResource("highlightSlackLines",!!_),(p=(m=i.getResource("renderSystem"))==null?void 0:m.requestRender)==null||p.call(m,i)}function l(_,{fromToggle:m=!1}={}){var S,y;const p=!!_,E=((e==null?void 0:e.lineLayeringEnabled)??!0)!==p;return E&&!r()?(t.lineLayeringToggle&&(t.lineLayeringToggle.checked=(e==null?void 0:e.lineLayeringEnabled)??!0),!1):(e&&(e.lineLayeringEnabled=p),xh(i,p),(y=(S=i.getResource("cableSolverBackend"))==null?void 0:S.invalidate)==null||y.call(S),!m&&t.lineLayeringToggle&&(t.lineLayeringToggle.checked=p),E&&m&&typeof s=="function"&&s(),!0)}function d(_,{fromToggle:m=!1}={}){const p=!!_;e&&(e.closedLoopMotorsEnabled=p),yh(i,p),!m&&t.closedLoopMotorsToggle&&(t.closedLoopMotorsToggle.checked=p)}function u(_){Gf(i,_),t.motorStrength&&(t.motorStrength.value=String(_)),h()}function h(){var m,p;vh(i);const _=Vf(i);t.motorStrengthValue&&(t.motorStrengthValue.textContent=_),t.motorStrength&&(t.motorStrength.disabled=i.query([xt]).length===0,(p=(m=t.motorStrength).setAttribute)==null||p.call(m,"aria-valuetext",_))}function f(_,m){const p=Tc(i,_,m);if(e&&(e.physicsSubsteps=p),t.physicsSubsteps){const E=t.physicsSubsteps;if(![...E.options].some(S=>Number(S.value)===p)){const S=E.ownerDocument.createElement("option");S.value=S.textContent=String(p),E.add(S)}E.value=String(p)}}function g(){var _,m,p;if((_=t.motorStrength)==null||_.addEventListener("input",()=>{u(Number(t.motorStrength.value))}),(m=t.physicsSubsteps)==null||m.addEventListener("change",()=>{f(Number(t.physicsSubsteps.value))}),t.showForcesToggle?(t.showForcesToggle.addEventListener("change",()=>{o(t.showForcesToggle.checked,{fromToggle:!0})}),o(t.showForcesToggle.checked,{fromToggle:!0})):o(!1),t.colorThemeSelect){for(const[y,A]of Object.entries(Xr)){const T=t.colorThemeSelect.ownerDocument.createElement("option");T.value=y,T.textContent=A.label,t.colorThemeSelect.append(T)}const E=(p=globalThis.window)==null?void 0:p.frameElement,S=E==null?void 0:E.hasAttribute("data-site-theme");if(t.colorThemeSelect.addEventListener("change",()=>{a(t.colorThemeSelect.value),S||qf(t.colorThemeSelect.value)}),S){const y=()=>a(E.dataset.siteTheme);y(),new MutationObserver(y).observe(E,{attributeFilter:["data-site-theme"]})}else a(Xf()??Us)}t.highlightSlackToggle&&(t.highlightSlackToggle.addEventListener("change",()=>{c(t.highlightSlackToggle.checked)}),c(t.highlightSlackToggle.checked)),t.lineLayeringToggle?(t.lineLayeringToggle.addEventListener("change",()=>{l(t.lineLayeringToggle.checked,{fromToggle:!0})}),l(t.lineLayeringToggle.checked,{fromToggle:!0})):l(!0),t.closedLoopMotorsToggle?(t.closedLoopMotorsToggle.addEventListener("change",()=>{d(t.closedLoopMotorsToggle.checked,{fromToggle:!0})}),d(t.closedLoopMotorsToggle.checked,{fromToggle:!0})):d(!1)}return f((e==null?void 0:e.physicsSubsteps)??i.getResource("physicsSubsteps")??1,{override:(e==null?void 0:e.physicsSubsteps)!==void 0}),o((e==null?void 0:e.showConstraintForces)??!1),l((e==null?void 0:e.lineLayeringEnabled)??!0),d((e==null?void 0:e.closedLoopMotorsEnabled)??!1),u(i.getResource("motorStrength")??1),{get lineLayeringEnabled(){return(e==null?void 0:e.lineLayeringEnabled)??!0},get closedLoopMotorsEnabled(){return(e==null?void 0:e.closedLoopMotorsEnabled)??!1},get showConstraintForces(){return(e==null?void 0:e.showConstraintForces)??!1},setPhysicsSubstepsState:f,setShowConstraintForcesState:o,setLineLayeringEnabledState:l,setClosedLoopMotorsEnabledState:d,syncMotorStrengthState:h,bindUi:g}}const $f=Math.PI/180,_o="#7ae2ff",Zs=new WeakMap,Lr=(i,e,t)=>Number.isFinite(i)?Math.min(Math.max(i,e),t):e,Bn=i=>Number.isFinite(i)?Math.abs(i*1e3)>=10?(i*1e3).toFixed(1):(i*1e3).toFixed(2):"--",yo=i=>Number.isFinite(i)?`${(i*100).toFixed(1)}%`:"--",cl=i=>typeof i=="string"&&/^#[0-9a-fA-F]{6}$/.test(i.trim())?i.trim():null,ll=()=>{var i,e;return((e=(i=globalThis.performance)==null?void 0:i.now)==null?void 0:e.call(i))??Date.now()};function Ir(i){return typeof i!="string"?"":i.replace(/[&<>"']/g,e=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"})[e])}class vo{constructor(){this.min=1e-7,this.logRatio=Math.log(1.02),this.counts=new Float64Array(Math.ceil(Math.log(10/this.min)/this.logRatio)+1),this.reset()}reset(){this.counts.fill(0),this.count=0,this.sumSquares=0,this.max=0}observe(e){const t=e<=this.min?0:Math.min(this.counts.length-1,Math.ceil(Math.log(e/this.min)/this.logRatio));this.counts[t]+=1,this.count+=1,this.sumSquares+=e*e,e>this.max&&(this.max=e)}rms(){return this.count>0?Math.sqrt(this.sumSquares/this.count):NaN}quantile(e){if(this.count===0)return NaN;const t=e*this.count;let n=0;for(let s=0;s<this.counts.length;s+=1)if(n+=this.counts[s],n>=t)return Math.min(this.max,s===0?this.min:this.min*Math.exp(s*this.logRatio));return this.max}}function jf(i,e,t,n,s,r,o,a,c){const l=o-n,d=a-s,u=c-r,h=l*l+d*d+u*u,f=h>0?Lr(((i-n)*l+(e-s)*d+(t-r)*u)/h,0,1):0;return Math.hypot(i-(n+f*l),e-(s+f*d),t-(r+f*u))}const Zf=Object.freeze([{key:"shapeP95",label:"Shape 95%",weight:45,scale:.001},{key:"shapeRms",label:"Shape RMS",weight:20,scale:6e-4},{key:"cornerError",label:"Corners",weight:10,scale:.001},{key:"settleDistance",label:"Ringing",weight:5,scale:.005},{key:"offset",label:"Offset",weight:10,scale:.005},{key:"missedSteps",label:"Missed steps",weight:10,scale:20}]);class Kf{constructor({hudElement:e=null}={}){var t,n,s,r;this.hudElement=e||null,this.machineId=null,this.machineLabel=null,this.machineTintColor=null,this.hudAccentColor=_o,this.visibilityCallback=null,this._lastHudHidden=null,this.entries=[],this.corners=[],this.totalExtrusion=0,this.enabled=!0,this.contourHistogram=new vo,this.trackingHistogram=new vo,this.shapeHistogram=new vo,this.remoteSystem=null,this.boundExtrusionListener=o=>this.recordExtrusion(o),this.motorDiagnosticsProvider=null,this.qualityDetailsExpanded=!1,this.missedStepsExpanded=!1,this.detailsExpandedCallback=null,this.metrics=null,this.metricsDirty=!0,this.lastHudRefreshMs=-1/0,this.tolerance=5e-4,this.fineTolerance=25e-5,this.penaltyHardThreshold=.0015,this.contourSearchWindow=.005,this.travelSyncExtrusion=.1,this.cornerAngleThreshold=45*$f,this.cornerWindow=.006,this.cornerSettleWindow=.016,this.hudRefreshIntervalMs=250,this.boundHudPointerDown=o=>this._handleHudToggle(o,!1),this.boundHudClick=o=>this._handleHudToggle(o,!0),(n=(t=this.hudElement)==null?void 0:t.addEventListener)==null||n.call(t,"pointerdown",this.boundHudPointerDown),(r=(s=this.hudElement)==null?void 0:s.addEventListener)==null||r.call(s,"click",this.boundHudClick),this._resetAccumulators()}setVisibilityCallback(e){this.visibilityCallback=typeof e=="function"?e:null,this._notifyHudVisibility()}setDetailsExpandedCallback(e){this.detailsExpandedCallback=typeof e=="function"?e:null}_notifyHudVisibility(){if(!this.hudElement||!this.visibilityCallback)return;const e=this.hudElement.classList.contains("sim-hidden");if(this._lastHudHidden!==e){this._lastHudHidden=e;try{this.visibilityCallback(!e)}catch{}}}setMachineContext({id:e=null,label:t=null,tintColor:n=null}={}){var s;this.machineId=typeof e=="string"&&e.length>0?e:null,this.machineLabel=typeof t=="string"&&t.length>0?t:null,this.machineTintColor=cl(n),this.hudAccentColor=this.machineTintColor||_o,(s=this.hudElement)==null||s.style.setProperty("--quality-accent",this.hudAccentColor),this.refreshHud(!0)}attachRemoteSystem(e){if(typeof(e==null?void 0:e.setExtrusionListener)!="function"||this.remoteSystem===e)return;this.detachRemoteSystem();let t=Zs.get(e);t||(t={monitors:new Set,listener:n=>{for(const s of t.monitors)try{s.boundExtrusionListener(n)}catch(r){console.warn("QualityMonitor: extrusion listener error",r)}}},Zs.set(e,t),e.setExtrusionListener(t.listener)),t.monitors.add(this),this.remoteSystem=e}setMotorDiagnosticsProvider(e){this.motorDiagnosticsProvider=typeof e=="function"?e:null,this.refreshHud(!0)}detachRemoteSystem(){if(!this.remoteSystem)return;const e=Zs.get(this.remoteSystem);if(e&&(e.monitors.delete(this),e.monitors.size===0)){try{this.remoteSystem.setExtrusionListener(null)}catch{}Zs.delete(this.remoteSystem)}this.remoteSystem=null}_resetAccumulators(){this.extrusionCursor=0,this.entryIndex=0,this.nextCornerIndex=0,this.activeCorners=[],this.sampleCount=0,this.withinToleranceCount=0,this.withinFineToleranceCount=0,this.contourHistogram.reset(),this.trackingHistogram.reset(),this.shapeHistogram.reset(),this.contourHorizontalSumSquares=0,this.contourVerticalSumSquares=0,this.offsetNormal=[0,0,0,0,0,0],this.offsetRight=[0,0,0],this.offsetEstimate=new Float64Array(3),this.alongPathSum=0,this.cornerStats={count:0,deviationSum:0,deviationMax:0,overshootSum:0,overshootMax:0,settleSum:0,settleMax:0}}reset({keepReference:e=!1}={}){this.metricsDirty=!0,this.metrics=null,this._resetAccumulators(),e||(this.entries=[],this.corners=[],this.totalExtrusion=0),this.refreshHud()}dispose(){var e,t,n,s;this.detachRemoteSystem(),this.setVisibilityCallback(null),(t=(e=this.hudElement)==null?void 0:e.removeEventListener)==null||t.call(e,"pointerdown",this.boundHudPointerDown),(s=(n=this.hudElement)==null?void 0:n.removeEventListener)==null||s.call(n,"click",this.boundHudClick),this.hudElement=null}clearReference(){this.reset({keepReference:!1})}setReferenceSegments(e){if(!Array.isArray(e)||e.length===0){this.clearReference();return}this._prepareEntries(e),this._prepareCorners(),this.reset({keepReference:!0})}recordExtrusion(e){if(!e||this.entries.length===0||this.machineId&&e.machineId!==this.machineId)return;const t=e.pos,n=Number(e.length);if(!Array.isArray(t)||t.length<3||!(n>0))return;const[s,r,o]=[Number(t[0]),Number(t[1]),Number(t[2])];!Number.isFinite(s)||!Number.isFinite(r)||!Number.isFinite(o)||(this._recordNormalizedExtrusion(s,r,o,n,this.enabled?e:null),this.enabled&&ll()-this.lastHudRefreshMs>=this.hudRefreshIntervalMs&&this.refreshHud())}setEnabled(e){const t=!!e;this.enabled!==t&&(this.enabled=t,this.enabled?this.refreshHud(!0):this.hudElement&&(this.hudElement.classList.add("sim-hidden"),this._notifyHudVisibility()))}runFinalCheck(){if(this.entries.length!==0){for(const e of this.activeCorners)this._finalizeCorner(e);this.activeCorners=[],this.metricsDirty=!0,this.refreshHud(!0)}}getMetrics(){return this.metrics?{...this.metrics}:null}get progress(){return this.totalExtrusion>0?this.extrusionCursor/this.totalExtrusion:NaN}_prepareEntries(e){this.entries=[];let t=0,n=0;for(const o of e){const a=o==null?void 0:o.start,c=o==null?void 0:o.end,l=Number(o==null?void 0:o.extrusion);if(!Array.isArray(a)||!Array.isArray(c)||!(l>0))continue;const d=[Number(a[0]),Number(a[1]),Number(a[2])],u=[Number(c[0]),Number(c[1]),Number(c[2])];if(!d.every(Number.isFinite)||!u.every(Number.isFinite))continue;const h=[u[0]-d[0],u[1]-d[1],u[2]-d[2]],f=Math.hypot(h[0],h[1],h[2]),g=this.entries[this.entries.length-1],_=!!g&&g.length>0&&f>0&&Math.hypot(d[0]-g.end[0],d[1]-g.end[1],d[2]-g.end[2])<1e-9;this.entries.push({start:d,end:u,delta:h,length:f,tangent:f>0?h.map(m=>m/f):[0,0,0],contiguous:_,arcStart:t,extrusionStart:n,extrusion:l}),t+=f,n+=l}this.totalExtrusion=n;const s=this.entries.length,r={count:s,startX:new Float64Array(s),startY:new Float64Array(s),startZ:new Float64Array(s),deltaX:new Float64Array(s),deltaY:new Float64Array(s),deltaZ:new Float64Array(s),inverseLengthSq:new Float64Array(s),arcStart:new Float64Array(s),arcEnd:new Float64Array(s)};this.entries.forEach((o,a)=>{[r.startX[a],r.startY[a],r.startZ[a]]=o.start,[r.deltaX[a],r.deltaY[a],r.deltaZ[a]]=o.delta,r.inverseLengthSq[a]=o.length>0?1/(o.length*o.length):0,r.arcStart[a]=o.arcStart,r.arcEnd[a]=o.arcStart+o.length}),this.referenceArrays=r}_prepareCorners(){this.corners=[];const e=this.entries,t=new Float64Array(e.length),n=new Float64Array(e.length);for(let s=0;s<e.length;s+=1)t[s]=e[s].contiguous?t[s-1]:e[s].arcStart;for(let s=e.length-1;s>=0;s-=1)n[s]=s+1<e.length&&e[s+1].contiguous?n[s+1]:e[s].arcStart+e[s].length;for(let s=1;s<e.length;s+=1){const r=e[s];if(!r.contiguous)continue;const o=e[s-1].tangent,a=r.tangent,c=Math.acos(Lr(o[0]*a[0]+o[1]*a[1]+o[2]*a[2],-1,1));c<this.cornerAngleThreshold||this.corners.push({arcLength:r.arcStart,vertex:r.start,angle:c,windowStart:Math.max(t[s],r.arcStart-this.cornerWindow),windowEnd:Math.min(n[s],r.arcStart+Math.max(this.cornerWindow,this.cornerSettleWindow)),settleEnd:Math.min(n[s],r.arcStart+this.cornerSettleWindow)})}for(let s=0;s+1<this.corners.length;s+=1)this.corners[s].settleEnd=Math.min(this.corners[s].settleEnd,this.corners[s+1].arcLength)}_locateIntended(e,t,n,s){const r=this.entries,o=this.extrusionCursor+.5*s;let a=this.entryIndex;for(;a+1<r.length&&r[a+1].extrusionStart<=o;){const u=r[a+1];if(!u.contiguous&&this.extrusionCursor-u.extrusionStart<=this.travelSyncExtrusion){const h=r[a].end;if(Math.hypot(e-h[0],t-h[1],n-h[2])<Math.hypot(e-u.start[0],t-u.start[1],n-u.start[2]))break}a+=1}const c=r[a+1];if(c&&!c.contiguous&&c.extrusionStart-o<=this.travelSyncExtrusion){const u=r[a].end;(e-c.start[0])**2+(t-c.start[1])**2+(n-c.start[2])**2<(e-u[0])**2+(t-u[1])**2+(n-u[2])**2&&(a+=1,this.extrusionCursor=c.extrusionStart)}this.entryIndex=a;const l=r[a],d=Lr((this.extrusionCursor-l.extrusionStart)/l.extrusion,0,1);this._intendedArc=l.arcStart+d*l.length,this._intendedX=l.start[0]+d*l.delta[0],this._intendedY=l.start[1]+d*l.delta[1],this._intendedZ=l.start[2]+d*l.delta[2]}_scanReference(e,t,n,s,r,o){const a=this.referenceArrays,c=this._intendedArc-this.contourSearchWindow,l=this._intendedArc+this.contourSearchWindow;let d=this.entryIndex;for(;d>0&&a.arcEnd[d-1]>=c;)d-=1;let u=this.entryIndex;for(;u+1<a.count&&a.arcStart[u+1]<=l;)u+=1;let h=1/0,f=0,g=0,_=0,m=1/0,p=0,E=0,S=0;for(let y=d;y<=u;y+=1){const A=a.startX[y],T=a.startY[y],C=a.startZ[y],I=a.deltaX[y],x=a.deltaY[y],v=a.deltaZ[y],b=a.inverseLengthSq[y];let P=((e-A)*I+(t-T)*x+(n-C)*v)*b;P=P<0?0:P>1?1:P;let N=e-(A+P*I),k=t-(T+P*x),K=n-(C+P*v),Q=N*N+k*k+K*K;Q<h&&(h=Q,f=N,g=k,_=K),P=((s-A)*I+(r-T)*x+(o-C)*v)*b,P=P<0?0:P>1?1:P,N=s-(A+P*I),k=r-(T+P*x),K=o-(C+P*v),Q=N*N+k*k+K*K,Q<m&&(m=Q,p=N,E=k,S=K)}this._contourDistance=Math.sqrt(h),this._contourDx=f,this._contourDy=g,this._contourDz=_,this._shapeDistance=Math.sqrt(m),this._shapeDx=p,this._shapeDy=E,this._shapeDz=S}_recordNormalizedExtrusion(e,t,n,s,r=null){this._locateIntended(e,t,n,s),this.extrusionCursor+=s;const o=e-this._intendedX,a=t-this._intendedY,c=n-this._intendedZ,[l,d,u]=this.entries[this.entryIndex].tangent,h=this._updateOffsetEstimate(),f=e-h[0],g=t-h[1],_=n-h[2];this._scanReference(e,t,n,f,g,_);const m=this._contourDistance;this.shapeHistogram.observe(this._shapeDistance),this.trackingHistogram.observe(Math.hypot(o,a,c));const p=o*l+a*d+c*u,E=this.offsetNormal;if(E[0]+=1-l*l,E[1]-=l*d,E[2]-=l*u,E[3]+=1-d*d,E[4]-=d*u,E[5]+=1-u*u,this.offsetRight[0]+=o-l*p,this.offsetRight[1]+=a-d*p,this.offsetRight[2]+=c-u*p,this.alongPathSum+=p,this.contourHistogram.observe(m),this.contourHorizontalSumSquares+=this._contourDx**2+this._contourDy**2,this.contourVerticalSumSquares+=this._contourDz**2,this.sampleCount+=1,m<=this.tolerance&&(this.withinToleranceCount+=1),m<=this.fineTolerance&&(this.withinFineToleranceCount+=1),this._accumulateCorners(f,g,_,this._intendedArc),r&&typeof r=="object"){const S=m>this.tolerance?Lr((m-this.tolerance)/(this.penaltyHardThreshold-this.tolerance),0,1):0;r.penalty=S,r.qualityColor=S<=0?"#ffffff":`rgb(255, ${Math.round(255*(1-.75*S))}, ${Math.round(255*(1-.75*S))})`}this.metricsDirty=!0}_updateOffsetEstimate(){const e=this.offsetEstimate;if(this.sampleCount===0)return e.fill(0),e;const t=1e-6*this.sampleCount,[n,s,r,o,a,c]=this.offsetNormal,l=n+t,d=o+t,u=c+t,h=d*u-a*a,f=r*a-s*u,g=s*a-r*d,_=l*u-r*r,m=s*r-l*a,p=l*d-s*s,E=l*h+s*f+r*g,[S,y,A]=this.offsetRight;return e[0]=(h*S+f*y+g*A)/E,e[1]=(f*S+_*y+m*A)/E,e[2]=(g*S+m*y+p*A)/E,e}_accumulateCorners(e,t,n,s){for(;this.nextCornerIndex<this.corners.length&&this.corners[this.nextCornerIndex].windowStart<=s;)this.activeCorners.push({corner:this.corners[this.nextCornerIndex++],deviation:1/0,overshoot:0,settleSamples:[],before:!1,after:!1,hasLastSample:!1,lastX:0,lastY:0,lastZ:0});const r=this.activeCorners;let o=0;for(let a=0;a<r.length;a+=1){const c=r[a],l=c.corner;if(s>l.windowEnd){this._finalizeCorner(c);continue}if(s-l.arcLength<=this.cornerWindow){const d=l.vertex,u=c.hasLastSample?jf(d[0],d[1],d[2],c.lastX,c.lastY,c.lastZ,e,t,n):Math.hypot(e-d[0],t-d[1],n-d[2]);u<c.deviation&&(c.deviation=u)}c.hasLastSample=!0,c.lastX=e,c.lastY=t,c.lastZ=n,s<l.arcLength?c.before=!0:s>l.arcLength&&(c.after=!0,s-l.arcLength<=this.cornerWindow&&this._shapeDistance>c.overshoot&&(c.overshoot=this._shapeDistance),s<=l.settleEnd&&c.settleSamples.push(s-l.arcLength,this._shapeDx,this._shapeDy,this._shapeDz)),r[o++]=c}r.length=o}_finalizeCorner(e){if(!e.before||!e.after||!Number.isFinite(e.deviation))return;const t=e.settleSamples,n=t.length/4,s=Math.max(1,Math.floor(n/4)),r=[0,0,0];for(let c=n-s;c<n;c+=1)r[0]+=t[4*c+1]/s,r[1]+=t[4*c+2]/s,r[2]+=t[4*c+3]/s;let o=0;for(let c=n-1;c>=0;c-=1)if(Math.hypot(t[4*c+1]-r[0],t[4*c+2]-r[1],t[4*c+3]-r[2])>this.tolerance){o=c+1<n?t[4*(c+1)]:t[4*c];break}const a=this.cornerStats;a.count+=1,a.deviationSum+=e.deviation,a.deviationMax=Math.max(a.deviationMax,e.deviation),a.overshootSum+=e.overshoot,a.overshootMax=Math.max(a.overshootMax,e.overshoot),a.settleSum+=o,a.settleMax=Math.max(a.settleMax,o)}_computeMetrics(){const e=this.sampleCount,t=this.cornerStats;return{samples:e,progress:this.progress,tolerance:this.tolerance,withinTolerance:e>0?this.withinToleranceCount/e:NaN,fineTolerance:this.fineTolerance,withinFineTolerance:e>0?this.withinFineToleranceCount/e:NaN,shapeRms:this.shapeHistogram.rms(),shapeP95:this.shapeHistogram.quantile(.95),contourRms:this.contourHistogram.rms(),contourP95:this.contourHistogram.quantile(.95),contourMax:e>0?this.contourHistogram.max:NaN,contourHorizontalRms:e>0?Math.sqrt(this.contourHorizontalSumSquares/e):NaN,contourVerticalRms:e>0?Math.sqrt(this.contourVerticalSumSquares/e):NaN,trackingRms:this.trackingHistogram.rms(),trackingP95:this.trackingHistogram.quantile(.95),trackingMax:e>0?this.trackingHistogram.max:NaN,meanOffset:e>0?Array.from(this._updateOffsetEstimate()):[NaN,NaN,NaN],meanLag:e>0?-this.alongPathSum/e:NaN,cornerCount:t.count,cornerDeviationAvg:t.count>0?t.deviationSum/t.count:NaN,cornerDeviationMax:t.count>0?t.deviationMax:NaN,cornerOvershootAvg:t.count>0?t.overshootSum/t.count:NaN,cornerOvershootMax:t.count>0?t.overshootMax:NaN,settleDistanceAvg:t.count>0?t.settleSum/t.count:NaN,settleDistanceMax:t.count>0?t.settleMax:NaN}}_composeScore(e,t){if(!(e.samples>0))return{score:NaN,scoreDeductions:[]};const n={shapeP95:e.shapeP95,shapeRms:e.shapeRms,cornerError:e.cornerCount>0?Math.max(e.cornerDeviationAvg,e.cornerOvershootAvg):0,settleDistance:e.cornerCount>0?e.settleDistanceAvg:0,offset:Math.hypot(...e.meanOffset),missedSteps:t},s=Zf.map(r=>({label:r.label,points:r.weight*(1-Math.exp(-n[r.key]/r.scale))}));return{score:100-s.reduce((r,o)=>r+o.points,0),scoreDeductions:s}}refreshHud(e=!1){if(this.lastHudRefreshMs=ll(),this.entries.length===0){this.metrics=null,this.metricsDirty=!1,this.hudElement&&(this.hudElement.textContent="Quality metrics available once a reference path is loaded.",this.hudElement.classList.add("sim-hidden"),this._notifyHudVisibility());return}this.metricsDirty&&(this.metrics=this._computeMetrics(),this.metricsDirty=!1);let t={totalMissedSteps:0,motors:[]};if(typeof this.motorDiagnosticsProvider=="function")try{const d=this.motorDiagnosticsProvider();t={totalMissedSteps:d.totalMissedSteps,motors:d.motors}}catch{}if(Object.assign(this.metrics,this._composeScore(this.metrics,t.totalMissedSteps)),!this.hudElement)return;if(!e&&!this.enabled){this.hudElement.classList.add("sim-hidden"),this._notifyHudVisibility();return}const n=this.metrics,s=cl(this.machineTintColor)||this.hudAccentColor||_o;this.hudElement.style.setProperty("--quality-accent",s);const r=(d,u)=>`<div class="quality-hud__metric"><span>${d}</span><span>${u}</span></div>`,o=(d,u)=>`${Bn(d)} / ${Bn(u)} mm`,a=(d,u,h)=>`${Bn(d)} / ${Bn(u)} / ${Bn(h)} mm`,c=Number.isFinite(n.score)?n.score.toFixed(0):"--",l=Array.isArray(t.motors)&&t.motors.length>0?t.motors.map(d=>r(Ir(d.axis),d.closedLoop?"closed loop":`${d.missedSteps} (${d.slips} slips, net ${d.netSlips>=0?"+":""}${d.netSlips})`)).join(""):r("No motors","--");this.hudElement.innerHTML=[`<div class="quality-hud__header"><span class="quality-hud__swatch${this.machineTintColor?"":" quality-hud__swatch--empty"}"${this.machineTintColor?` style="background-color: ${s};"`:""}></span><span class="quality-hud__title">${Ir(this.machineLabel||this.machineId||"Machine")}</span></div>`,`<div class="quality-hud__summary quality-hud__summary--primary"><span class="quality-hud__summary-copy">Quality <strong>${c}</strong></span><button type="button" class="quality-hud__toggle" data-section="quality-details" aria-expanded="${this.qualityDetailsExpanded}" aria-label="${this.qualityDetailsExpanded?"Hide quality details":"Show quality details"}">${this.qualityDetailsExpanded?"▲":"▼"}</button></div>`,`<div class="quality-hud__details${this.qualityDetailsExpanded?"":" quality-hud__details--hidden"}">`+r("Score deductions",Ir(n.scoreDeductions.filter(d=>d.points>=.5).map(d=>`${d.label} −${d.points.toFixed(0)}`).join(", ")||"none"))+r("Shape error RMS / 95%",o(n.shapeRms,n.shapeP95))+r("Path deviation RMS / 95% / max",a(n.contourRms,n.contourP95,n.contourMax))+r(`Path within ${Bn(n.fineTolerance)} mm`,yo(n.withinFineTolerance))+r(`Path within ${Bn(n.tolerance)} mm`,yo(n.withinTolerance))+r("Path deviation RMS horiz. / vert.",o(n.contourHorizontalRms,n.contourVerticalRms))+r("Position error RMS / 95% / max",a(n.trackingRms,n.trackingP95,n.trackingMax))+r("Mean offset X / Y / Z",a(...n.meanOffset))+r("Mean lag along path",`${Bn(n.meanLag)} mm`)+r(`Corner deviation avg / max (${n.cornerCount})`,o(n.cornerDeviationAvg,n.cornerDeviationMax))+r("Corner overshoot avg / max",o(n.cornerOvershootAvg,n.cornerOvershootMax))+r("Corner settling avg / max",o(n.settleDistanceAvg,n.settleDistanceMax))+r("Progress",yo(n.progress))+"</div>",`<div class="quality-hud__summary quality-hud__summary--secondary"><span class="quality-hud__summary-copy">Missed Steps <strong>${t.totalMissedSteps}</strong></span><button type="button" class="quality-hud__toggle" data-section="missed-steps" aria-expanded="${this.missedStepsExpanded}" aria-label="${this.missedStepsExpanded?"Hide missed step details":"Show missed step details"}">${this.missedStepsExpanded?"▲":"▼"}</button></div>`,`<div class="quality-hud__details${this.missedStepsExpanded?"":" quality-hud__details--hidden"}">${l}</div>`].join(""),this.hudElement.classList.remove("sim-hidden"),this._notifyHudVisibility()}_handleHudToggle(e,t){var r,o,a,c,l;const n=(o=(r=e==null?void 0:e.target)==null?void 0:r.closest)==null?void 0:o.call(r,".quality-hud__toggle");if(!n||(t?((e==null?void 0:e.detail)??0)>0:Number.isFinite(e.button)&&e.button!==0))return;(a=e.preventDefault)==null||a.call(e);const s=(c=n.dataset)==null?void 0:c.section;if(s==="quality-details")this.qualityDetailsExpanded=!this.qualityDetailsExpanded,(l=this.detailsExpandedCallback)==null||l.call(this,this.qualityDetailsExpanded);else if(s==="missed-steps")this.missedStepsExpanded=!this.missedStepsExpanded;else return;this.refreshHud(!0)}}const Jf=4;function Qf(i,e){return i.axis.localeCompare(e.axis,void 0,{numeric:!0,sensitivity:"base"})}function bh(i,e){var s;const t=typeof e=="string"&&e.length>0?e:null,n=[];for(const r of i.query([xt,ei])){const o=((s=i.getComponent(r,yn))==null?void 0:s.id)||"default";t&&o!==t||n.push(r)}return n}function ep(i,e=null){if(!(!i||typeof i.query!="function"||typeof i.getComponent!="function"))for(const t of bh(i,e))i.getComponent(t,xt).missedSteps=0}function tp(i,e=null){var o;const t={totalMissedSteps:0,motors:[]};if(!i||typeof i.query!="function"||typeof i.getComponent!="function")return t;const n=((o=i.getResource)==null?void 0:o.call(i,ph))===!0,s=[];for(const a of bh(i,e)){const c=i.getComponent(a,xt),l=i.getComponent(a,ei),d=typeof l.axis=="string"&&l.axis.length>0?l.axis.toUpperCase():`Motor ${a}`,u=Number.isFinite(c.missedSteps)?Math.max(0,Math.round(c.missedSteps)):0,h=Number.isFinite(c.currentMissedSteps)?Math.round(c.currentMissedSteps):0;s.push({axis:d,closedLoop:n||!!c.closedLoop,slips:u,netSlips:h,missedSteps:u*Jf})}return s.sort(Qf),{totalMissedSteps:s.reduce((a,c)=>a+c.missedSteps,0),motors:s}}const ul=20,np=500;function ip({document:i,world:e,state:t,hudElement:n,historyHud:s,historyToggle:r,historyList:o,qualityToggle:a,getMachines:c,getMachineDisplayName:l,getReferenceOverlayState:d,onDetailsExpandedChange:u}){const h=new Map,f=[];t&&(t.qualityEnabled=a?!!a.checked:!1);let g=!1;const _=()=>!!(t!=null&&t.qualityEnabled);function m(J){if(typeof J=="function")for(const z of h.values())z!=null&&z.monitor&&J(z.monitor,z)}const p=J=>{var F;const z=(F=J==null?void 0:J.monitor)==null?void 0:F.hudElement;return z instanceof HTMLElement&&!z.classList.contains("sim-hidden")};function E(){u==null||u(Array.from(h.values()).some(J=>{var z;return((z=J==null?void 0:J.monitor)==null?void 0:z.qualityDetailsExpanded)&&p(J)}))}function S(){n&&(n.classList.toggle("sim-hidden",!Array.from(h.values()).some(p)),E())}function y(J){var w;if(!J||!n)return null;let z=(w=h.get(J.id))==null?void 0:w.monitor;const F=!z;if(F){const V=i.createElement("div");V.className="quality-hud__card sim-hidden",V.dataset.machineId=J.id,n.appendChild(V),z=new Kf({hudElement:V}),z.setVisibilityCallback(S),z.setDetailsExpandedCallback(E),h.set(J.id,{monitor:z})}if(z.setMachineContext({id:J.id,label:l(J),tintColor:J.tintColor||null}),z.setMotorDiagnosticsProvider(()=>tp(e,J.id)),z.setEnabled(_()),F){const V=d==null?void 0:d();V!=null&&V.segments&&z.setReferenceSegments(V.segments),S()}return z}function A(J){var w;const z=(w=h.get(J))==null?void 0:w.monitor;if(!z)return;const F=z.hudElement;z.setVisibilityCallback(null),z.setDetailsExpandedCallback(null),z.detachRemoteSystem(),F instanceof HTMLElement&&F.parentElement&&F.parentElement.removeChild(F),z.dispose(),h.delete(J),S()}function T(){for(const J of Array.from(h.keys()))A(J)}function C(J,{fromToggle:z=!1}={}){const F=!!J;t&&(t.qualityEnabled=F),m(w=>w.setEnabled(F)),!z&&a&&(a.checked=F),S()}function I(J={}){ep(e),m(z=>z.reset(J))}function x(J=!1){m(z=>z.refreshHud(J))}function v(){let J=1/0;return m(z=>{J=Math.min(J,z.progress)}),Number.isFinite(J)?J:null}function b(){if(!(!s||!r||!o)){if(f.length===0){s.classList.add("sim-hidden"),r.setAttribute("aria-expanded","false"),r.textContent="Quality History ▼",o.classList.add("sim-hidden"),o.innerHTML="",g=!1;return}s.classList.remove("sim-hidden"),r.textContent=`Quality History (${f.length}) ${g?"▲":"▼"}`,r.setAttribute("aria-expanded",String(g)),o.classList.toggle("sim-hidden",!g),g&&(o.innerHTML=f.map(J=>{const z=Ir(`${J.machineLabel}, ${J.jobLabel}`),F=Number.isFinite(J.score)?Math.round(J.score).toString():"--";return`<div class="quality-history__item"><span class="quality-history__label">${z}</span><span class="quality-history__score">${F}</span></div>`}).join(""))}}function P(){f.length!==0&&(g=!g,b())}function N({activeJobId:J,lastRecordedJobId:z,currentJobDescriptor:F}){var X;if(J==null||z===J)return!1;const w=c(),V=(F==null?void 0:F.label)||(F==null?void 0:F.name)||(F==null?void 0:F.key)||"Program",ee=Date.now();let se=!1;for(const[te,fe]of h.entries()){const le=fe==null?void 0:fe.monitor,_e=(X=typeof(le==null?void 0:le.getMetrics)=="function"?le.getMetrics():le==null?void 0:le.metrics)==null?void 0:X.score;if(!Number.isFinite(_e))continue;const Te=w.find(Se=>Se.id===te);f.push({machineId:te,jobLabel:V,machineLabel:l(Te),score:_e,timestamp:ee}),se=!0}return se&&(f.sort((te,fe)=>fe.score!==te.score?fe.score-te.score:fe.timestamp-te.timestamp),f.length>ul&&(f.length=ul),b()),!0}function k(J){J&&m(z=>{z.attachRemoteSystem(J),z.refreshHud()})}function K(J={}){return m(z=>z.runFinalCheck()),N(J)}function Q(){var J;if(!a){t&&(t.qualityEnabled=!1);return}if(!n){a.checked=!1,a.disabled=!0,a.setAttribute("aria-disabled","true"),t&&(t.qualityEnabled=!1);return}a.addEventListener("change",()=>C(a.checked,{fromToggle:!0})),C(a.checked,{fromToggle:!0}),(J=i.defaultView)==null||J.setInterval(()=>{_()&&x()},np)}return{get enabled(){return _()},get monitors(){return h},get historyRecords(){return f},forEachQualityMonitor:m,getPrintProgress:v,updateQualityHudVisibility:S,ensureQualityMonitorForMachine:y,removeQualityMonitor:A,clearQualityMonitors:T,setQualityEnabledState:C,resetQualityMonitors:I,refreshAllQualityMonitors:x,updateQualityHistoryUI:b,toggleQualityHistory:P,recordQualityHistoryEntry:N,attachToRemoteSystem:k,runFinalQualityChecks:K,bindUi:Q}}const It={GCODE:"gcode",MCU_TEXT:"mcu-text",MCU_SERIAL:"mcu-serial",USD_STAGE:"usd-stage",RRF_CAN:"rrf-can",RRF_CAN_BINARY:"rrf-can-binary"},sp=new Map([[".gcode",It.GCODE],[".gc",It.GCODE],[".txt",It.MCU_TEXT],[".log",It.MCU_TEXT],[".serial",It.MCU_SERIAL],[".usda",It.USD_STAGE],[".csv",It.RRF_CAN],[".can",It.RRF_CAN_BINARY]]);function ba(i){if(typeof i!="string")return null;const e=i.trim();if(!e)return null;const t=e.toLowerCase();for(const[n,s]of sp)if(t.endsWith(n))return s;return null}function hl(i){return i===It.MCU_TEXT||i===It.MCU_SERIAL}function dl(i){return i===It.RRF_CAN||i===It.RRF_CAN_BINARY}const fl=Object.freeze({hangprinterLogo:Object.freeze({gcode:"public/gcode/Hangprinter_logo6.gcode",referencePresetKey:"hangprinterLogo"}),straightMoves:Object.freeze({gcode:"public/gcode/draw_squares_bigger.gcode",referencePresetKey:"straightMovesBigger"})}),rp="slideprinter.usda";function qr(i,e){return Vr(`public/usd_scenes/${i}`,e)??Vr(`public/usd_scenes/${i}`,!1)}const Ea=Object.freeze({hangprinterLogo:{url:new URL("/hp-sim5/gcode/Hangprinter_logo6.gcode",import.meta.url).href,label:"Hangprinter Logo (G-code)",color:"#e3a572"},straightMoves:{url:new URL("/hp-sim5/gcode/draw_squares.gcode",import.meta.url).href,label:"Draw Squares (G-code)",color:"#79b1e0"},copacabanaPlaneATracker:{url:new URL("/hp-sim5/gcode/copacabana_planeA_tracker.gcode",import.meta.url).href,label:"PlaneA · FARO tracker (13.9 kg)",includeTravel:!0,color:"#79b1e0"},straightMovesBigger:{url:new URL("/hp-sim5/gcode/draw_squares_bigger.gcode",import.meta.url).href,label:"Draw Bigger Squares (G-code)",color:"#79b1e0"}});function Ta(i,e,t=[]){var r;if(!fl[i]){if(t.length!==1)return null;const o=qr(t[0],e),a=o==null?void 0:o.reference_replay,c=a==null?void 0:a.streams[i];return c?{path:c,rrfConfig:o.rrf_config,referencePresetKey:a.referencePresetKey,traceEntity:a.traceEntity,preserveTiming:!0,kinematicMotors:!!((r=a.kinematicStreams)!=null&&r.includes(i)),format:It.RRF_CAN_BINARY}:null}const n=fl[i],s=[...t,rp].map(o=>qr(o,e===!0)).find(Boolean);return{path:s.compiled_commands[n.gcode].rrf,rrfConfig:s.rrf_config,format:It.RRF_CAN_BINARY,referencePresetKey:n.referencePresetKey}}function op(i,e,t){const n=t.map(r=>r.sourceKey).filter(Boolean);if(!Ta(i,e,n))return[];const s=new Map;for(const r of t){const o=Ta(i,e,r.sourceKey?[r.sourceKey]:[]);if(!o)continue;const a=`${o.path}
${o.rrfConfig}`;s.has(a)||s.set(a,{...o,machineIds:[]}),s.get(a).machineIds.push(r.id)}return[...s.values()]}function ap(i){return i==="hangprinterLogo"?"Print Logo":i==="straightMoves"?"Print Squares":i}function cp(i,e=(n=>(n=(t=>(t=globalThis.window)==null?void 0:t.location)())==null?void 0:n.href)()){if(typeof i!="string"||i.length===0)return null;try{return new URL(i,e).pathname}catch{return i}}const Yi=.001,lp=1e-6,up=/\(.*?\)/g;function hp(i,{includeTravel:e=!1}={}){if(typeof i!="string"||i.length===0)return{segments:[],bounds:null};const t={minX:1/0,minY:1/0,minZ:1/0,maxX:-1/0,maxY:-1/0,maxZ:-1/0},n=[],s={position:{X:0,Y:0,Z:0},extruder:0,positionAbsolute:!0,extrusionAbsolute:!0,feedRate:null},r=([o,a,c])=>{!Number.isFinite(o)||!Number.isFinite(a)||!Number.isFinite(c)||(t.minX=Math.min(t.minX,o),t.maxX=Math.max(t.maxX,o),t.minY=Math.min(t.minY,a),t.maxY=Math.max(t.maxY,a),t.minZ=Math.min(t.minZ,c),t.maxZ=Math.max(t.maxZ,c))};for(const o of i.split(/\r?\n/)){let a=o.trim();if(!a||a.startsWith(";"))continue;a=a.replace(up,"");const c=a.indexOf(";");if(c>=0&&(a=a.slice(0,c)),a=a.trim(),!a)continue;const l=a.split(/\s+/),d=l[0].toUpperCase(),u=d.charAt(0),h=Number.parseInt(d.slice(1),10);if(u==="M"&&(h===82||h===83)){s.extrusionAbsolute=h===82;continue}if(u==="G"&&(h===90||h===91)){s.positionAbsolute=h===90;continue}if(u==="G"&&h===92){for(const y of l.slice(1)){const A=y.charAt(0).toUpperCase(),T=Number.parseFloat(y.slice(1));Number.isFinite(T)&&(A==="X"||A==="Y"||A==="Z"?s.position[A]=T:A==="E"&&(s.extruder=T))}continue}if(!(u==="G"&&(h===0||h===1)))continue;const f={...s.position},g={...s.position};let _=null,m=s.feedRate;for(const y of l.slice(1)){if(y.length<2)continue;const A=y.charAt(0).toUpperCase(),T=Number.parseFloat(y.slice(1));Number.isFinite(T)&&(A==="X"||A==="Y"||A==="Z"?g[A]=s.positionAbsolute?T:s.position[A]+T:A==="E"?_=T:A==="F"&&(m=T))}const p=_==null?0:s.extrusionAbsolute?_-s.extruder:_,E=_==null?s.extruder:s.extrusionAbsolute?_:s.extruder+_,S=Math.hypot(g.X-f.X,g.Y-f.Y,g.Z-f.Z);if(p>lp||e&&S>0){const y={start:[f.X,f.Y,f.Z],end:[g.X,g.Y,g.Z],extrusion:p,feedRate:Number.isFinite(m)?m:null,length:S};n.push(y),r(y.start),r(y.end)}s.position=g,s.extruder=E,s.feedRate=m}return{segments:n,bounds:Number.isFinite(t.minX)?t:null}}function dp(i,e=Yi){const t=((i==null?void 0:i.segments)??[]).map(r=>({start:r.start.map(o=>o*e),end:r.end.map(o=>o*e),extrusion:r.extrusion,feedRate:r.feedRate,length:r.length*e})),n=i==null?void 0:i.bounds,s=n?{minX:n.minX*e,minY:n.minY*e,minZ:n.minZ*e,maxX:n.maxX*e,maxY:n.maxY*e,maxZ:n.maxZ*e}:null;return{segments:t,bounds:s}}function fp({world:i,state:e,dom:t,quality:n}={}){const s=new Map;let r=0,o=null;const a=()=>e.referenceOverlay;function c(){var k;const v=t.referenceToggle;if(!v)return;const b=a(),P=Array.isArray(b.segments)&&b.segments.length>0;v.disabled=!P,v.checked=P&&!!b.visible;const N=v.closest("label");P&&((k=b.metadata)!=null&&k.label)?N==null||N.setAttribute("title",`Reference: ${b.metadata.label}`):N==null||N.removeAttribute("title")}function l({force:v=!1}={}){const b=a(),P=i.getResource("renderSystem");typeof(P==null?void 0:P.setReferencePaths)!="function"||!v&&!b.dirty||(P.setReferencePaths(b.segments||[],{color:b.color,metadata:b.metadata,visible:b.visible}),b.dirty=!1)}function d(v,{metadata:b=null,color:P=null}={}){var k;const N=a();r+=1,N.segments=Array.isArray(v)?v:null,N.metadata=b,N.key=(b==null?void 0:b.key)||null,typeof P=="string"&&P.length>0?N.color=P:N.color||(N.color="#79b1e0"),N.dirty=!0,N.segments||(N.visible=!1),c(),(k=n==null?void 0:n.forEachQualityMonitor)==null||k.call(n,K=>K.setReferenceSegments(N.segments)),l({force:!0})}function u(v){const b=a(),P=!!v;P||(r+=1),b.visible!==P&&(b.visible=P,b.dirty=!0,c(),l({force:!0}))}async function h(v,b,{includeTravel:P=!1,metadataOverrides:N={},color:k=null,setActive:K=!1,makeVisible:Q=!1}={}){var F;const J=K?++r:null;let z=v?s.get(v):null;if(!z){const w=hp(await b(),{includeTravel:P}),V=dp(w);let ee=0,se=0;for(const te of w.segments)ee+=te.length,se+=te.extrusion;const X={...N,bounds:V.bounds,originalBounds:w.bounds,segmentCount:V.segments.length,units:{source:"mm",simulation:"m",scale:Yi},totals:{lengthSim:ee*Yi,extrusion:se}};!X.key&&v&&(X.key=v),typeof k=="string"&&k&&(X.color=k),z={segments:V.segments,metadata:X,color:k||X.color||"#79b1e0"},v&&s.set(v,z)}return K&&(J===r||s.get(v)===z)&&J===r&&(d(z.segments,{metadata:z.metadata,color:z.color||k||((F=z.metadata)==null?void 0:F.color)}),Q&&u(!0)),z}async function f(v,{setActive:b=!0,makeVisible:P=!1}={}){const N=Ea[v];if(!(N!=null&&N.url))return null;const k=`preset:${v}`;try{return await h(k,async()=>{const K=await fetch(N.url,{cache:"no-cache"});if(!K.ok)throw new Error(`Failed to fetch G-code from ${N.url}: ${K.status}`);return K.text()},{metadataOverrides:{key:k,label:N.label||v,source:{type:"preset",presetKey:v,href:N.url}},includeTravel:N.includeTravel,color:N.color,setActive:b,makeVisible:P})}catch(K){return console.error("hp-sim-3d: failed to load preset G-code reference",v,K),null}}async function g(v,{setActive:b=!0,makeVisible:P=!1}={}){if(!v)return null;const N=`upload:${v.name}:${v.size}:${v.lastModified}`;try{return await h(N,()=>v.text(),{metadataOverrides:{key:N,label:v.name,source:{type:"upload",name:v.name,size:v.size},uploadedAt:Date.now()},color:"#76c5bb",setActive:b,makeVisible:P})}catch(k){return console.error("hp-sim-3d: failed to parse uploaded G-code reference",k),null}}function _(v,b,P){var N;v==null||v.setAttribute("aria-pressed",String(P)),v==null||v.classList.toggle("is-active",P),b==null||b.classList.toggle("sim-hidden",!P),(N=b==null?void 0:b.closest(".sim-tool-button"))==null||N.classList.toggle("is-open",P)}const m=()=>{var v;return _(t.positionTraceBtn,t.positionTraceClearBtn,!!((v=i.getResource("renderSystem"))!=null&&v.positionTraceEnabled))},p=()=>{var P;const v=i.getResource("renderSystem"),b=!!(v!=null&&v.measureEnabled);_(t.measureBtn,t.measureClearBtn,b),b||(P=v==null?void 0:v.clearPositionTracePreview)==null||P.call(v)},E=v=>`(${(v.x/Yi).toFixed(2)}, ${(v.y/Yi).toFixed(2)}, ${((Number.isFinite(v.z)?v.z:0)/Yi).toFixed(2)})`;function S(v,b){var k,K;const P=(k=v.resolvePositionTracePoint)==null?void 0:k.call(v,i,b.clientX,b.clientY);if(P!=null&&P.point)return P.point;const N=(K=v.projectClientToSim)==null?void 0:K.call(v,b.clientX,b.clientY);return!N||!Number.isFinite(N.x)||!Number.isFinite(N.y)?null:{x:N.x,y:N.y,z:Number.isFinite(N.z)?N.z:0}}function y(v){var N,k;const b=i.getResource("renderSystem"),P=b!=null&&b.measureEnabled&&v.target===t.canvas?S(b,v):null;P?(k=b.setPositionTracePreview)==null||k.call(b,P,E(P)):(N=b==null?void 0:b.clearPositionTracePreview)==null||N.call(b)}function A(v){const b=i.getResource("renderSystem"),P=v.pointerType==="mouse"&&v.button===0||v.pointerType==="touch"||v.pointerType==="pen";o=b!=null&&b.measureEnabled&&v.target===t.canvas&&P?{pointerId:v.pointerId,clientX:v.clientX,clientY:v.clientY,startedAtMs:performance.now(),moved:!1}:null}function T(v){!o||v.pointerId!==o.pointerId||(v.clientX-o.clientX)**2+(v.clientY-o.clientY)**2>36&&(o.moved=!0)}function C(v){var K,Q,J;if(!o||v.pointerId!==o.pointerId)return;const b=o;if(o=null,b.moved||performance.now()-b.startedAtMs>350||v.target!==t.canvas)return;const P=i.getResource("renderSystem"),N=P!=null&&P.measureEnabled?S(P,v):null;if(!N||!Number.isFinite(N.x)||!Number.isFinite(N.y))return;const k=E(N);(K=P.addMeasureMarker)==null||K.call(P,N.x,N.y,k,N.z),(Q=P.setPositionTracePreview)==null||Q.call(P,N,k),(J=P.update)==null||J.call(P,i,0)}function I(){var v,b;o=null,(b=(v=i.getResource("renderSystem"))==null?void 0:v.clearPositionTracePreview)==null||b.call(v)}function x(){var b;(b=t.referenceToggle)==null||b.addEventListener("change",()=>{var P;((P=a().segments)==null?void 0:P.length)>0&&u(t.referenceToggle.checked)});const v=(P,N,k,K,Q,J)=>{P==null||P.addEventListener("click",z=>{var w;z.preventDefault();const F=i.getResource("renderSystem");typeof(F==null?void 0:F[K])=="function"&&(F[K](!F[k]),(w=F.update)==null||w.call(F,i,0),J())}),N==null||N.addEventListener("click",z=>{var w,V;z.preventDefault(),z.stopPropagation();const F=i.getResource("renderSystem");(w=F==null?void 0:F[Q])==null||w.call(F),(V=F==null?void 0:F.update)==null||V.call(F,i,0)})};v(t.positionTraceBtn,t.positionTraceClearBtn,"positionTraceEnabled","setPositionTraceEnabled","clearPositionTracePoints",m),v(t.measureBtn,t.measureClearBtn,"measureEnabled","setMeasureEnabled","clearMeasureMarkers",p),c()}return{bindUi:x,getState:a,setSegments:d,setVisibility:u,syncToRenderSystem:l,loadForPreset:f,loadFromFile:g,updateReferenceToggleUI:c,updatePositionTraceToggleUI:m,updateMeasureToggleUI:p,handleMeasurePointerDown:A,handleMeasurePointerMove:T,handleMeasurePointerUp:C,clearMeasurePointer:I,updatePositionTracePreviewFromPointer:y}}const Eh=.01,Th=200,xo=1.2,So=.001;function Mo(i,e=Eh,t=Th){return Math.min(Math.max(i,e),t)}const pl="hp-sim-3d.welcomeDismissed",bo=320,pp=280,mp=24,gp=18;function ml(i,e,t,n,s,r){return!!i&&n-i.timeMs<=s&&Math.hypot(e-i.clientX,t-i.clientY)<=r}function gl(i,e,t){return{clientX:i,clientY:e,timeMs:t}}function _p(i,e){return e?null:i}function yp({navigationCursorActive:i,clickDetail:e}){return!!i&&Number.isFinite(e)&&e>=3}function vp({navigationCursorActive:i,lastCanvasTap:e,lastNavigationCursorTap:t,clientX:n,clientY:s,nowMs:r,movementPx:o,durationMs:a,maxDelayMs:c,maxDistancePx:l,maxMovementPx:d,maxDurationMs:u}){return![n,s,r,o,a].every(Number.isFinite)||o>d||a>u?"ignore":i&&ml(t,n,s,r,c,l)?"hide":ml(e,n,s,r,c,l)?"focus":"remember"}function xp({document:i,window:e,world:t,state:n,dom:s,runtime:r,machines:o,machineMenu:a,inspectionTools:c}={}){const l=typeof e.matchMedia=="function",d=l?e.matchMedia("(max-width: 600px)"):null,u=l?e.matchMedia("(max-width: 600px), (max-height: 500px)"):null,h=()=>d?d.matches:e.innerWidth<=600,f=()=>u?u.matches:h();let g=null,_=!1,m,p=!1,E=null;const S=new Map,y=new Set;let A=!1,T=null,C=null,I=Number.NEGATIVE_INFINITY;const x=()=>t.systems.find(D=>D instanceof Ec)||null,v=()=>({scaleMultiplier:n.view.scale,offsetX:n.view.offsetX,offsetY:n.view.offsetY,offsetZ:n.view.offsetZ});function b(D,H){D&&(D.disabled=!!H,D.toggleAttribute("aria-disabled",D.disabled))}const P=()=>g??_;function N(){var H;const D=P();if((H=s.secondaryControls)==null||H.classList.toggle("sim-hidden",!D),s.secondaryToggleBtn){s.secondaryToggleBtn.setAttribute("aria-expanded",String(D));const U=D?"Hide simulation controls":"Show simulation controls";s.secondaryToggleBtn.title=g!==null?`${U} (Alt-click to reset)`:U}}function k(){if(p&&h())m===void 0&&(m=g),g=!1;else if(m!==void 0)g=m,m=void 0;else return;N()}function K(D){p=!!D,k()}function Q(){var D;(D=s.welcomeHint)==null||D.classList.add("sim-hidden");try{e.localStorage.setItem(pl,"1")}catch{}}function J(){var D;(D=s.simButtons)==null||D.classList.toggle("is-printing",!!n.printActive),_=o.getMachines().length>0&&!f(),N(),n.printActive&&Q()}function z(){s.qualityToggleLabel&&(s.qualityToggleLabel.textContent=h()?"Live QC":"Live Quality Checks")}function F(D){b(s.speedSlowerBtn,!D),b(s.speedFasterBtn,!D)}function w(){const D=r.isStageReady()&&o.getMachines().length>0;b(s.zoomInBtn,!D||n.view.scale>=Th-So),b(s.zoomOutBtn,!D||n.view.scale<=Eh+So)}function V(D,{clearExtrusions:H=!1}={}){var re,ce,pe,W;const U=t.getResource("renderSystem");typeof(U==null?void 0:U.setViewTransform)=="function"&&(U.setViewTransform(D),(re=U.setNavigationCursorVisible)==null||re.call(U,n.navigationCursorActive),(ce=c==null?void 0:c.syncToRenderSystem)==null||ce.call(c,{force:!0}),H&&((pe=U.clearExtrusions)==null||pe.call(U),(W=U.clearPositionTrace)==null||W.call(U,{keepMarkers:!0})))}function ee(D={},H={}){var re,ce;if(o.getMachines().length===0){w();return}typeof D.scale=="number"&&(n.view.scale=Mo(D.scale)),typeof D.offsetX=="number"&&(n.view.offsetX=D.offsetX),typeof D.offsetY=="number"&&(n.view.offsetY=D.offsetY),typeof D.offsetZ=="number"&&(n.view.offsetZ=D.offsetZ);const U=v();(ce=(re=x())==null?void 0:re.setViewTransform)==null||ce.call(re,U),V(U,H),w()}function se(D={}){typeof D.scale=="number"&&(n.view.scale=Mo(D.scale)),typeof D.offsetX=="number"&&(n.view.offsetX=D.offsetX),typeof D.offsetY=="number"&&(n.view.offsetY=D.offsetY),typeof D.offsetZ=="number"&&(n.view.offsetZ=D.offsetZ),V(v(),{clearExtrusions:!0}),w()}function X(){var H;const D=x();!D||typeof D.setViewChangeListener!="function"||E===D||((H=E==null?void 0:E.setViewChangeListener)==null||H.call(E,null),D.setViewChangeListener(se),E=D)}function te(){var ce,pe;const D=s.canvas;if(!D)return;const H=Math.max(1,Math.floor(D.clientWidth)),U=Math.max(1,Math.floor(D.clientHeight)),re=D.width!==H||D.height!==U;re&&(D.width=H,D.height=U),(pe=(ce=t.getResource("renderSystem"))==null?void 0:ce.setCanvasSize)==null||pe.call(ce,D.width,D.height),re&&fe({clearExtrusions:!0})}function fe(D={}){var H,U;o.getMachines().length!==0&&(X(),ee(n.view,D),(U=(H=x())==null?void 0:H.setInteractionMode)==null||U.call(H,n.panModeActive?"pan":"select"))}function le(){n.view.scale=uh,n.view.offsetX=0,n.view.offsetY=0,n.view.offsetZ=0}function _e(D){var H,U;n.navigationCursorActive=!!D,(U=(H=t.getResource("renderSystem"))==null?void 0:H.setNavigationCursorVisible)==null||U.call(H,n.navigationCursorActive),n.navigationCursorActive||(C=null)}function Te(D){var H,U,re,ce;n.panModeActive=!!D,(H=s.panModeBtn)==null||H.setAttribute("aria-pressed",String(n.panModeActive)),(U=s.panModeBtn)==null||U.classList.toggle("is-active",n.panModeActive),s.simApp&&(s.simApp.style.cursor=n.panModeActive?"grab":""),(ce=(re=x())==null?void 0:re.setInteractionMode)==null||ce.call(re,n.panModeActive?"pan":"select")}function Se(){var D,H;k(),z(),(D=c==null?void 0:c.updateReferenceToggleUI)==null||D.call(c),Te(n.panModeActive),J(),(H=a==null?void 0:a.syncPlacement)==null||H.call(a)}function Ie(D,H){var pe,W;if(!H||!Number.isFinite(H.x)||!Number.isFinite(H.y))return!1;const U=D==null?void 0:D.board;if(!(U!=null&&U.scale))return!0;const re=Number.isFinite((pe=U.position)==null?void 0:pe.x)?U.position.x:0,ce=Number.isFinite((W=U.position)==null?void 0:W.y)?U.position.y:0;return Math.abs(H.x-re)<=Math.abs(U.scale.x||0)*.5+1e-6&&Math.abs(H.y-ce)<=Math.abs(U.scale.y||0)*.5+1e-6}function je(D,H){var W,$;if(!r.isStageReady()||o.getMachines().length===0)return!1;const U=t.getResource("renderSystem"),re=(W=U==null?void 0:U.projectClientToSim)==null?void 0:W.call(U,D,H);if(!Ie(U,re)||!Number.isFinite(re.z))return!1;const ce=($=bc(s.canvas,t,n.view.scale))==null?void 0:$.target,pe=ce&&Number.isFinite(ce.x)&&Number.isFinite(ce.y)&&Number.isFinite(ce.z)?ce:{x:n.view.offsetX,y:n.view.offsetY,z:n.view.offsetZ};return ee({offsetX:n.view.offsetX+re.x-pe.x,offsetY:n.view.offsetY+re.y-pe.y,offsetZ:n.view.offsetZ+re.z-pe.z},{clearExtrusions:!0}),_e(!0),!0}function ze(){S.clear(),y.clear(),A=!1,T=null,C=null}function O(D){y.delete(D),S.delete(D),y.size===0&&(A=!1)}function ut(D){D.pointerType==="touch"&&(y.add(D.pointerId),S.set(D.pointerId,{clientX:D.clientX,clientY:D.clientY,timeMs:performance.now()}),y.size>1&&(A=!0,T=null))}function He(D){if(D.pointerType!=="touch")return;const H=S.get(D.pointerId),U=A;if(O(D.pointerId),!H)return;if(U){y.size===0&&(T=null);return}const re=performance.now(),ce=vp({navigationCursorActive:n.navigationCursorActive,lastCanvasTap:T,lastNavigationCursorTap:C,clientX:D.clientX,clientY:D.clientY,nowMs:re,movementPx:Math.hypot(D.clientX-H.clientX,D.clientY-H.clientY),durationMs:re-H.timeMs,maxDelayMs:bo,maxDistancePx:mp,maxMovementPx:gp,maxDurationMs:pp});ce==="hide"?(_e(!1),D.preventDefault(),I=re,T=null):ce==="focus"?(je(D.clientX,D.clientY)?(D.preventDefault(),I=re,C=gl(D.clientX,D.clientY,re)):C=null,T=null):ce==="remember"?T=gl(D.clientX,D.clientY,re):y.size===0&&(T=null)}function Xe(D,H=null){if(!r.isStageReady()||o.getMachines().length===0)return;const U=Mo(D);if(Math.abs(U-n.view.scale)<So)return;const re=H&&s.canvas?_h(s.canvas,t,n.view.scale,H.x,H.y,H.x,H.y,U):null;ee({scale:U,offsetX:n.view.offsetX+((re==null?void 0:re.x)??0),offsetY:n.view.offsetY+((re==null?void 0:re.y)??0),offsetZ:n.view.offsetZ+((re==null?void 0:re.z)??0)},{clearExtrusions:!0})}function Ce(D){if(!r.isStageReady()||o.getMachines().length===0)return;D.preventDefault();const H=D.deltaMode===1?40:D.deltaMode===2?800:1,U=Number.isFinite(D.deltaY)?D.deltaY*H:0;if(U===0)return;const re=Math.pow(xo,Math.min(4,Math.max(.05,Math.abs(U)/240)));Xe(n.view.scale*(U<0?re:1/re),_p({x:D.clientX,y:D.clientY},n.navigationCursorActive))}const qe=()=>i.fullscreenElement||i.webkitFullscreenElement||i.msFullscreenElement||null;function q(){var U;const D=qe()===s.simApp,H=n.fullscreenActive;n.fullscreenActive=D,(U=s.simApp)==null||U.classList.toggle("is-fullscreen",D),s.fullscreenBtn&&(s.fullscreenBtn.textContent=D?"Exit Fullscreen":"Fullscreen",s.fullscreenBtn.setAttribute("aria-pressed",String(D)),b(s.fullscreenBtn,!1)),H!==D&&Xe(n.view.scale*(D?.5:2)),requestAnimationFrame(()=>te())}function ae(){var U,re,ce,pe;if(!s.simApp)return;const H=qe()===s.simApp?(U=i.exitFullscreen||i.webkitExitFullscreen||i.msExitFullscreen)==null?void 0:U.bind(i):(re=s.simApp.requestFullscreen||s.simApp.webkitRequestFullscreen||s.simApp.msRequestFullscreen)==null?void 0:re.bind(s.simApp);try{(pe=(ce=H==null?void 0:H())==null?void 0:ce.catch)==null||pe.call(ce,W=>console.warn("Slideprinter demo: fullscreen request failed.",W))}catch(W){console.warn("Slideprinter demo: fullscreen request failed.",W)}}function ve(D){var re,ce,pe;if(!s.speedStatusEl)return;const H=(pe=(ce=(re=r.getGameControls)==null?void 0:re.call(r))==null?void 0:ce.isAtMaxSpeed)==null?void 0:pe.call(ce),U=!Number.isFinite(D)||D<=0?"1":D>=100?D.toFixed(0):String(parseFloat(D.toFixed(D>=10?1:2)));s.speedStatusEl.textContent=H?"target speed: Max":`target speed: ${U}x realtime`,s.speedStatusEl.classList.remove("sim-hidden")}function L(){var H,U;t.clear();const D=t.getResource("renderSystem");(H=D==null?void 0:D.resetVisuals)==null||H.call(D),(U=D==null?void 0:D.update)==null||U.call(D,t,0),le(),_e(!1),ze(),Te(!1),b(s.panModeBtn,!0),w()}function M(D){F(D),b(s.panModeBtn,!D),w(),J()}function Y(){var H,U,re,ce,pe,W,$,oe,xe,be,me,Le,G,Ee,ge;let D=!1;try{D=e.localStorage.getItem(pl)==="1"}catch{}(H=s.welcomeHint)==null||H.classList.toggle("sim-hidden",D),(U=s.welcomeHintDismissBtn)==null||U.addEventListener("click",Q),(re=s.zoomInBtn)==null||re.addEventListener("click",de=>{de.preventDefault(),Xe(n.view.scale*xo)}),(ce=s.zoomOutBtn)==null||ce.addEventListener("click",de=>{de.preventDefault(),Xe(n.view.scale/xo)}),(pe=s.panModeBtn)==null||pe.addEventListener("click",de=>{de.preventDefault(),Te(!n.panModeActive)}),(W=s.fullscreenBtn)==null||W.addEventListener("click",de=>{de.preventDefault(),ae()}),($=s.secondaryToggleBtn)==null||$.addEventListener("click",de=>{de.preventDefault(),g=de.altKey||de.metaKey?null:!P(),N()}),(oe=s.canvas)==null||oe.addEventListener("pointerdown",de=>{var he,ue;(he=e.getSelection())==null||he.removeAllRanges(),(ue=c==null?void 0:c.handleMeasurePointerDown)==null||ue.call(c,de),ut(de)}),(xe=s.canvas)==null||xe.addEventListener("pointerup",de=>{var he;(he=c==null?void 0:c.handleMeasurePointerUp)==null||he.call(c,de),He(de)}),(be=s.canvas)==null||be.addEventListener("pointercancel",de=>{var he;(he=c==null?void 0:c.clearMeasurePointer)==null||he.call(c),de.pointerType==="touch"&&O(de.pointerId)}),(me=s.canvas)==null||me.addEventListener("click",de=>{performance.now()-I<=bo||yp({navigationCursorActive:n.navigationCursorActive,clickDetail:de.detail})&&(_e(!1),de.preventDefault())}),(Le=s.canvas)==null||Le.addEventListener("dblclick",de=>{performance.now()-I<=bo||je(de.clientX,de.clientY)&&de.preventDefault()}),(G=s.canvas)==null||G.addEventListener("wheel",Ce,{passive:!1}),(Ee=s.canvas)==null||Ee.addEventListener("pointermove",de=>{var he,ue;(he=c==null?void 0:c.handleMeasurePointerMove)==null||he.call(c,de),(ue=c==null?void 0:c.updatePositionTracePreviewFromPointer)==null||ue.call(c,de)}),(ge=s.canvas)==null||ge.addEventListener("pointerleave",()=>{var de;return(de=c==null?void 0:c.clearMeasurePointer)==null?void 0:de.call(c)});for(const de of["fullscreenchange","webkitfullscreenchange","msfullscreenchange"])i.addEventListener(de,q);e.addEventListener("resize",()=>{te(),Se()}),typeof(d==null?void 0:d.addEventListener)=="function"?d.addEventListener("change",Se):typeof(d==null?void 0:d.addListener)=="function"&&d.addListener(Se),i.addEventListener("keydown",de=>{var at,Je;if(de.defaultPrevented||de.repeat)return;const he=de.target,ue=((at=he==null?void 0:he.tagName)==null?void 0:at.toUpperCase())||"";if(he!=null&&he.isContentEditable||["INPUT","TEXTAREA","SELECT"].includes(ue)||(Je=he==null?void 0:he.closest)!=null&&Je.call(he,"dialog[open]"))return;const Ue={r:s.resetBtn,R:s.resetBtn," ":s.pauseBtn,Spacebar:s.pauseBtn,">":s.speedFasterBtn,"<":s.speedSlowerBtn,s:s.referenceToggle,S:s.referenceToggle,q:s.qualityToggle,Q:s.qualityToggle}[de.key];Ue&&!Ue.disabled&&(Ue.click(),de.preventDefault())}),z(),F(!1),N(),w()}return{bindUi:Y,isMobileLayout:h,setQualityDetailsExpanded:K,setButtonDisabled:b,updatePrintingState:J,setSpeedButtonsEnabled:F,setSceneControlsEnabled:M,updateZoomButtonState:w,showSpeedStatus:ve,handleLayoutChange:Se,syncCanvasDimensions:te,reapplyViewState:fe,resetViewStateDefaults:le,setNavigationCursorActive:_e,resetCanvasTapTracking:ze,setPanMode:Te,resetForEmptyScene:L}}const Eo=12,Sp=3e3;function _l({document:i,window:e,dom:t,isMobileLayout:n=()=>!1}={}){let s=!1,r=null,o=!1,a=!1,c=!1;const l=T=>{var C,I;return T instanceof Node&&(((C=t.machinesMenu)==null?void 0:C.contains(T))||((I=t.machinesToggle)==null?void 0:I.contains(T)))};function d(){t.machinesMenu&&(t.machinesMenu.style.left="",t.machinesMenu.style.right="",t.machinesMenu.style.transform="")}function u(){var P;if(!s||!n()||!t.machinesMenu||!t.machinesToggle){(!n()||s)&&d();return}const T=(P=t.machinesContainer??t.machinesMenu.parentElement)==null?void 0:P.getBoundingClientRect(),C=t.machinesToggle.getBoundingClientRect(),I=t.machinesMenu.getBoundingClientRect(),x=e.innerWidth||i.documentElement.clientWidth||0;if(!T||!I||x<=0)return;const v=Math.max(Eo,x-I.width-Eo),b=Math.max(Eo,Math.min(C.left+C.width/2-I.width/2,v));t.machinesMenu.style.left=`${b-(T.left||0)}px`,t.machinesMenu.style.right="auto",t.machinesMenu.style.transform="none"}function h(){try{return e.matchMedia?e.matchMedia("(hover: hover) and (pointer: fine)").matches:!n()}catch{return!n()}}function f(){r!==null&&(e.clearTimeout(r),r=null)}function g(){o&&(f(),r=e.setTimeout(()=>{var T;if(r=null,!(!o||!s||a||c)){if((T=t.machinesMenu)!=null&&T.contains(i.activeElement)){c=!0;return}S()}},Sp))}function _(T){s&&T.target instanceof Node&&!l(T.target)&&S()}function m(T){s&&(T.key==="Escape"||T.key==="Esc")&&(T.preventDefault(),S({focusToggle:!0}))}function p(T){const C=T?"addEventListener":"removeEventListener";for(const I of["mousedown","touchstart","click"])i[C](I,_,!0);i[C]("keydown",m,!0)}function E(){var T,C,I;!t.machinesMenu||!t.machinesToggle||s||(s=!0,t.machinesMenu.classList.remove("sim-hidden"),t.machinesToggle.setAttribute("aria-expanded","true"),(T=t.machinesContainer)==null||T.setAttribute("data-open","true"),(e.requestAnimationFrame??(x=>e.setTimeout(x,0)))(()=>u()),(I=(C=t.machinesMenu.querySelector("input, button"))==null?void 0:C.focus)==null||I.call(C,{preventScroll:!0}),p(!0),o=!!t.machinesContainer&&h(),f(),o&&(a=[t.machinesMenu,t.machinesToggle].some(x=>x instanceof HTMLElement&&x.matches(":hover")),!a&&!c&&g()))}function S({focusToggle:T=!1}={}){var C;!t.machinesMenu||!t.machinesToggle||!s||(s=!1,t.machinesMenu.classList.add("sim-hidden"),t.machinesToggle.setAttribute("aria-expanded","false"),(C=t.machinesContainer)==null||C.setAttribute("data-open","false"),d(),p(!1),o=!1,a=!1,c=!1,f(),T&&t.machinesToggle.focus({preventScroll:!0}))}function y(T,C){T&&(T.addEventListener("mouseenter",()=>{a=!0,f()}),T.addEventListener("mouseleave",I=>{!o||C&&l(I==null?void 0:I.relatedTarget)||(a=!1,g())}),T.addEventListener("focusin",()=>{c=!0,f()}),T.addEventListener("focusout",I=>{C&&l(I==null?void 0:I.relatedTarget)||(c=!1,o&&g())}))}function A(){t.machinesMenu&&(t.machinesMenu.setAttribute("tabindex","-1"),y(t.machinesMenu,!0)),t.machinesToggle&&(t.machinesToggle.addEventListener("click",T=>{T.preventDefault(),s?S():E()}),y(t.machinesToggle,!1))}return{bindUi:A,open:E,close:S,syncPlacement:u}}const Ps=new $e(0,0,1),Mp=.002,bp=new Set(["CableJoint"]);class Ep{constructor(e=!1){this.paused=e}}const Cs=i=>{var e;return Array.isArray(i)?i:i&&typeof ArrayBuffer<"u"&&((e=ArrayBuffer.isView)!=null&&e.call(ArrayBuffer,i))?Array.from(i):i};function Yn(i,e){const t=ke(i,e);if(t==null)return null;const n=typeof t=="number"?t:Number(t);return Number.isFinite(n)?n:null}function Tp(i){for(const e of["spool:axisLocal","machine:axisLocal","physics:rotationAxis"]){const t=ke(i,e);if(Array.isArray(t)&&t.length>=2){const[n,s,r]=[Number(t[0]),Number(t[1]),Number(t[2]??0)];if(Number.isFinite(n)&&Number.isFinite(s)&&Number.isFinite(r))return Jc(new $e(n,s,r))}}return Jc(Ps)}function Fs(i,e){const t=e||"";return i?`${i}::${t}`:t}function io(i,e,t){if(typeof t!="string")return Fs(i,t);let n=t;return e&&t.startsWith(e)?n=t.slice(e.length).replace(/^\//,""):t.startsWith("/")&&(n=t.slice(1)),Fs(i,n.replace(/\//g,"::")||n)}function Ap(i){if(i==null)return null;let e=Cs(i);if(typeof e=="string"){const s=e.trim();if(!s)return null;e=Rp(s)}if(e=Cs(e),!Array.isArray(e))return null;const t=[],n=s=>{const r=Cs(s);if(!Array.isArray(r))return;const o=r.map(wp).filter(a=>a!==null);o.length>=2&&t.push(o)};return e.some(s=>Array.isArray(Cs(s)))?e.forEach(n):n(e),t.length>0?t:null}function Cp(i,e){if(!Array.isArray(i))return null;const t=Array.isArray(e)?e:[],n=[];for(const s of i){const r=[];let o=null;for(const a of s){if(typeof a=="number"){r.push(a);continue}const c=t.indexOf(a);if(c<0){o=a;break}r.push(c)}if(o!==null){console.warn(`setupScene: rigidBody:renderPolyline references ${o}, which is not a rigid body member; skipping that segment.`);continue}r.length>=2&&n.push(r)}return n.length>0?n:null}function Rp(i){let e=0;const t=()=>{for(;e<i.length&&/\s/.test(i[e]);)e+=1},n=()=>{if(t(),i[e]==="["){e+=1;const o=[];for(t();e<i.length&&i[e]!=="]";)o.push(n()),t(),i[e]===","&&(e+=1,t());return i[e]==="]"&&(e+=1),o}const s=e,r=i[e];if(r==="<"||r==='"'||r==="'"){const o=i.indexOf(r==="<"?">":r,e+1);e=o<0?i.length:o+1}else for(;e<i.length&&!/[,[\]\s]/.test(i[e]);)e+=1;return i.slice(s,e)};return n()}function wp(i){if(typeof i=="number")return Number.isInteger(i)?i:null;if(typeof i!="string")return null;const e=i.trim();if(!e)return null;if(/^-?\d+$/.test(e))return Number.parseInt(e,10);const t=e.startsWith("<")&&e.endsWith(">")||e.length>1&&(e[0]==='"'||e[0]==="'")?e.slice(1,-1).trim():e;return t.length>0?t:null}function Pp(i){return{stage:i}}function Lp(i,e="/World/SlideprinterScene"){var s;const t=typeof e=="string"&&e.length>0?e:"/World/SlideprinterScene",n=(i==null?void 0:i.stage)??i;return{parsedStage:{stage:n},scenePrimPath:t,sceneRoot:((s=n==null?void 0:n.GetPrimAtPath)==null?void 0:s.call(n,t))??null}}function Ah(i,e,t=[]){for(const n of(i==null?void 0:i.statements)??[]){if(n.type!=="definition")continue;const s=`${e}/${n.name}`,r=/Joint$/.test(n.defType??""),o=(n.statements??[]).some(a=>a.type==="declaration"&&/^physics:body[01]$/.test(a.reference??""));(r||o)&&!bp.has(n.defType)&&t.push(s),Ah(n,s,t)}return t}function Ip(i){const e=i.scenePrimPath.replace(/\/$/,"");if(!i.sceneRoot)return{...i,sceneRootPath:e,valid:!1,warnings:[`setupScene: Unable to find scene root at ${i.scenePrimPath}.`]};const t=Ah(i.sceneRoot,e);return t.length>0?{...i,sceneRootPath:e,valid:!1,warnings:t.map(n=>`setupScene: ${n} is a physics joint the simulator does not support. Only CableJoint prims are simulated; remove this joint or model it with cables.`)}:{...i,sceneRootPath:e,valid:!0,warnings:[]}}function Dr(i,e,t){i.addComponent(e,new ns(t.x,t.y,t.z,t.w)),i.addComponent(e,new Yd(t.x,t.y,t.z,t.w))}function Dp(i,e,t,n){t!==null&&i.addComponent(e,new Xd(t)),n!==null&&i.addComponent(e,new qd(n))}function Ch(i,e,t){typeof t=="number"&&Number.isFinite(t)&&t>0&&i.addComponent(e,new nh)}function yl(i,e,t,n,s){i.addComponent(e,new st(t.x,t.y,t.z)),i.addComponent(e,n!==null?new Zi(n[0],n[1],n[2]||0):new Zi(0,0,0)),i.addComponent(e,new qn(s)),i.addComponent(e,new Sc(t.x,t.y,t.z)),Ch(i,e,s)}function Np(i){const e=new xt,t=Yn(i,"stepper:holdingTorque"),n=Yn(i,"stepper:numPolePairs"),s=Yn(i,"stepper:dampingCoeff"),r=Yn(i,"stepper:maxSpeedRad");t!==null&&(e.holdingTorque=t),n!==null&&(e.numPolePairs=Math.round(n)),s!==null&&(e.dampingCoeff=s),r!==null&&(e.maxSpeedRad=r);for(const o of["coggingTorque","coggingFreq","coulombFriction","stictionTorque","stictionSpeed","windageCoeff"]){const a=Yn(i,`stepper:${o}`);a!==null&&(e[o]=a)}return e}function Up(i){const e=ke(i,"ecs:tags")||[];return e.includes("Spool")?"Spool":e.includes("Wheel")?"Wheel":e.includes("SwivelPulley")?"SwivelPulley":e.includes("Anchor")?"Anchor":e.includes("Pinhole")||e.includes("Eyelet")||e.includes("Attachment")?"Pinhole":null}function Fp(i,e,t,n){const s=Up(t);if(!s)return null;if(s==="SwivelPulley"){const o=["radius","swivel:axis","swivel:center"].filter(a=>ke(t,a)==null);if(o.length>0)throw new Error(`${i.sceneRootPath}/${t.name}: SwivelPulley is missing required attributes: ${o.join(", ")} (swivel:center is baked).`)}else if(s==="Spool"||s==="Wheel"){const o=["radius","physics:mass","physics:inertiaTensor"].filter(a=>ke(t,a)==null);if(o.length>0)throw new Error(`${i.sceneRootPath}/${t.name}: ${s} is missing required attributes: ${o.join(", ")}.`)}const r=n();return o=>{const{color:a,friction:c,restitution:l}=kd(i.stage,t),d=i.options.palette||null,u=i.options.namespace||null,h=u||"default",f=r.position.clone(),g=r.orientation,_=g.x!==0||g.y!==0||g.z!==0,m=o.createEntity();if(o.addComponent(m,new yn(h)),Dp(o,m,l,c),s==="Spool"||s==="Wheel"){const p=Tp(t),E=s==="Spool";E?(o.addComponent(m,new ts),o.addComponent(m,new ei(t.name.slice(-1).toUpperCase(),p,g)),o.addComponent(m,Np(t))):o.addComponent(m,new ei(null,p,g)),yl(o,m,f,ke(t,"physics:velocity"),ke(t,"physics:mass")),o.addComponent(m,new zt(ke(t,"radius")));const S=Number(ke(t,"height"));o.addComponent(m,new Ot("cylinder",E?(d==null?void 0:d.spool)??a??"#a0a0a0":(d==null?void 0:d.wheel)??(d==null?void 0:d.spool)??a??"#a0a0a0",E?void 0:{height:Number.isFinite(S)&&S>0?S:null})),Dr(o,m,g),o.addComponent(m,new Mc);const y=ke(t,"physics:angularVelocity");if(o.addComponent(m,y==null?new ji:new ji(Number(y[0]??0),Number(y[1]??0),Number(y[2]??0))),o.addComponent(m,new Ds(ke(t,"physics:inertiaTensor"),{axisLocal:p})),E)ke(t,"cable:linkable")&&o.addComponent(m,new In(f.x,f.y,f.z,g,null,p));else{const A=Yn(t,"bearing:frictionTorque");A!==null&&o.addComponent(m,new zd(A)),o.addComponent(m,new In(f.x,f.y,f.z,g,null,p))}}else if(s==="Anchor")o.addComponent(m,new st(f.x,f.y,f.z)),_&&Dr(o,m,g),o.addComponent(m,new zt(.01)),o.addComponent(m,new qn(-1)),o.addComponent(m,new Ot("circle",(d==null?void 0:d.anchor)??a??"#aaaaaa")),ke(t,"cable:linkable")&&o.addComponent(m,new In(f.x,f.y,f.z,g,Ps));else if(s==="SwivelPulley"){const[p,E]=["swivel:axis","swivel:center"].map(A=>new $e(...ke(t,A))),S=g.transformVector(p).normalize(),y=E.clone().subtract(f).normalize();o.addComponent(m,new st(E.x,E.y,E.z)),o.addComponent(m,new zt(ke(t,"radius"))),o.addComponent(m,new qn(-1)),o.addComponent(m,new Ot("cylinder",(d==null?void 0:d.wheel)??(d==null?void 0:d.spool)??a??"#a0a0a0",{height:Number(ke(t,"height"))||null})),o.addComponent(m,new In(E.x,E.y,E.z,null,y.cross(S).normalize())),o.addComponent(m,new th(f,S))}else{const p=ke(t,"physics:angularVelocity"),E=ke(t,"physics:inertiaTensor");o.addComponent(m,new ts),yl(o,m,f,ke(t,"physics:velocity"),ke(t,"physics:mass")),o.addComponent(m,new zt(ke(t,"radius")??Mp)),o.addComponent(m,new Ot("circle",(d==null?void 0:d.pinhole)??a??"#cccccc")),(p!==null||_)&&Dr(o,m,g),p!==null&&o.addComponent(m,new ji(Number(p[0]??0),Number(p[1]??0),Number(p[2]??0))),E!==null&&o.addComponent(m,new Ds(E,{axisLocal:Ps})),ke(t,"cable:linkable")&&o.addComponent(m,new In(f.x,f.y,f.z,g,Ps))}o.addComponent(m,new $t(t.name,ke(t,"ecs:tags")||[])),e.nameToEntityId.set(Fs(u,t.name),m)}}function Op(i,e,t){var o,a,c,l,d,u,h,f,g,_,m;const n=e.options.palette||null,s=e.options.namespace||null,r=s||"default";for(const p of t.rigidBodyPrims){const E=xi(p,"rigidBody:members"),S=E.length>0?E:xi(p,"rigidGroup:members");if(!(S!=null&&S.length))continue;const y=S.map(b=>t.nameToEntityId.get(io(s,e.sceneRootPath,b))).filter(b=>b!==void 0);if(y.length<2)continue;const A=new $e,T=new $e;let C=0;for(const b of y){const P=(o=i.getComponent(b,st))==null?void 0:o.pos,N=((a=i.getComponent(b,qn))==null?void 0:a.mass)??0,k=(c=i.getComponent(b,Zi))==null?void 0:c.vel;!P||!(N>0)||(A.add(P,N),k&&T.add(k,N),C+=N)}C>0&&(A.scale(1/C),T.scale(1/C));let I=_a(0);for(const b of y){const P=(l=i.getComponent(b,st))==null?void 0:l.pos,N=((d=i.getComponent(b,qn))==null?void 0:d.mass)??0;if(!(N>0)||!P)continue;const k=i.getComponent(b,Ds),K=((u=i.getComponent(b,ns))==null?void 0:u.quaternion)||new en;k&&(I=Kc(I,Hd(k.inertiaTensor,K))),I=Kc(I,Gd(N,P.clone().subtract(A)))}I[0][0]+I[1][1]+I[2][2]>0||(I=_a(C>0?C:0));const x=i.createEntity(),v=Cp(Ap(ke(p,"rigidBody:renderPolyline")??ke(p,"rigidGroup:renderPolyline")),S);i.addComponent(x,new yn(r)),i.addComponent(x,new $t(p.name,["RigidBody"])),i.addComponent(x,new st(A.x,A.y,A.z)),i.addComponent(x,new Zi(T.x,T.y,T.z)),i.addComponent(x,new qn(C)),Ch(i,x,C),i.addComponent(x,new Ot("line",(n==null?void 0:n.rigidBody)??(n==null?void 0:n.rigidGroup)??"#55ff88")),Dr(i,x,new en),i.addComponent(x,new ji(0,0,0)),i.addComponent(x,new Ds(I)),i.addComponent(x,new Sc(A.x,A.y,A.z)),i.addComponent(x,new Ns(y,v)),Vd(i,x);for(const b of y){const P=((h=i.getComponent(b,st))==null?void 0:h.pos)||new $e,N=((f=i.getComponent(b,ns))==null?void 0:f.quaternion)||new en,k=((g=i.getComponent(b,qn))==null?void 0:g.mass)??0;i.addComponent(b,new Ki(x,P.clone().subtract(A),N.clone().normalize(),k)),i.removeComponent(b,nh);const K=i.getComponent(b,qn);K&&(K.mass=0),(m=(_=i.getComponent(b,Zi))==null?void 0:_.vel)==null||m.set(new $e),t.entityToRigidBody.set(b,x)}}}function Bp(i,e,t){const n=i.options.palette||null,s=i.options.namespace||null,r=s||"default",o=`${i.sceneRootPath}/${t.name}`,a=_=>{const m=xi(t,_);if(m.length!==1)throw new Error(`${o}: CableJoint requires exactly one ${_} target.`);const p=io(s,i.sceneRootPath,m[0]);if(!e.nameToEntityId.has(p))throw new Error(`${o}: CableJoint ${_} target ${m[0]} did not resolve to a simulation body. Check the target path and its ecs:tags.`);return p},c=a("physics:body0"),l=a("physics:body1"),d=ke(t,"restLength"),u=ke(t,"localPos0"),h=ke(t,"localPos1"),f=Object.entries({restLength:d,localPos0:u,localPos1:h}).filter(([,_])=>_==null).map(([_])=>_);if(f.length>0)throw new Error(`${o}: CableJoint is missing required attributes: ${f.join(", ")}.`);const g=Fs(s,t.name);return e.jointEntityMap.set(g,null),_=>{const m=_.createEntity();_.addComponent(m,new yn(r)),_.addComponent(m,new $t(t.name,["CableJoint"])),_.addComponent(m,Vt.fromLocal(_,e.nameToEntityId.get(c),e.nameToEntityId.get(l),d,new $e(u[0],u[1],u[2]||0),new $e(h[0],h[1],h[2]||0))),_.addComponent(m,new Ot("line",(n==null?void 0:n.cable)??Wd)),e.jointEntityMap.set(g,m)}}function kp(i,e){const t=i.options.namespace||null,n=t||"default";return e.pathPrims.map(s=>{const r=xi(s,"cablePath:joints").map(o=>{const a=io(t,i.sceneRootPath,o);if(!e.jointEntityMap.has(a))throw new Error(`${i.sceneRootPath}/${s.name}: cablePath:joints target ${o} did not resolve to a CableJoint.`);return a});return o=>{const a=new vn(o,r.map(u=>e.jointEntityMap.get(u)),ke(s,"cablePath:linkTypes")?[...ke(s,"cablePath:linkTypes")]:null,ke(s,"cablePath:clockwise")?[...ke(s,"cablePath:clockwise")]:null,ke(s,"cablePath:stiffnessPerUnitLength")??1/0,ke(s,"cablePath:stored")?[...ke(s,"cablePath:stored")]:null,ke(s,"cablePath:halfWidth")??0,Yn(s,"cablePath:dampingPerUnitLength")??0,{initialLayeringEnabled:!0}),c=[["cablePath:hysteresisFraction","hysteresisFraction",u=>u>0],["cablePath:hysteresisRecoveryTime","hysteresisRecoveryTime",u=>u>=0],["cablePath:spoolRadialFlattening","spoolRadialFlattening",u=>u>=0],["cablePath:initialStorageTension","initialStorageTension",u=>u>=0],["cablePath:seriesCompliance","seriesCompliance",u=>u>=0]];for(const[u,h,f]of c){const g=Yn(s,u);g!==null&&f(g)&&(a[h]=g)}const l=ke(s,"cablePath:strainedSpoolStorage");typeof l=="boolean"?a.strainedSpoolStorage=l:typeof l=="number"&&Number.isFinite(l)&&(a.strainedSpoolStorage=l!==0);const d=o.createEntity();o.addComponent(d,a),o.addComponent(d,new yn(n)),o.addComponent(d,new $t(s.name,["CablePath"]))}})}function zp(i,e,t){var d,u;const n=e.options.namespace||null,s=n||"default",r=Cs(t.extruder.centerPaths),o=Array.isArray(r)?r.map(h=>t.nameToEntityId.get(io(n,e.sceneRootPath,h))).filter(h=>h!==void 0):[];i.query([vt]).length===0&&i.addComponent(i.createEntity(),new vt);const a=i.getComponent(i.query([vt])[0],vt);if(!a)return;for(const h of["centerSources","centerOffsets","centerSourceOffsets","tipOffsets","coldEndOffsets"])(!a[h]||typeof a[h]!="object")&&(a[h]={});const c=(h,f)=>{f?h[s]=f:delete h[s]};c(a.centerSources,o.length>0?o.slice():null),c(a.centerOffsets,t.extruder.prim&&t.extruder.authoredPos?t.extruder.authoredPos.clone():null),c(a.tipOffsets,((d=t.extruder.tipOffset)==null?void 0:d.clone())??null),c(a.coldEndOffsets,((u=t.extruder.coldEndOffset)==null?void 0:u.clone())??null);const l=o.map(h=>{var f;return(f=i.getComponent(h,st))==null?void 0:f.pos}).filter(Boolean);if(l.length>0){const h=l.reduce((f,g)=>f.add(g),new $e).scale(1/l.length);a.centerSourceOffsets[s]=l.map(f=>f.clone().subtract(h))}else delete a.centerSourceOffsets[s]}function Hp(i){const{stage:e,sceneRoot:t,options:n}=i,s=!!n.append,r=n.canvas,o=1.7,a=(r==null?void 0:r.clientWidth)??(r==null?void 0:r.width)??0,c=(r==null?void 0:r.clientHeight)??(r==null?void 0:r.height)??0,l=c/o;let d=null;if(!s){const u=e.GetPrimAtPath("/World/PhysicsScene"),h=ke(u,"physics:gravityDirection"),f=ke(u,"physics:gravityMagnitude"),g=e.ast.descriptor.assignments.find(_=>_.type==="assignment"&&_.identifier==="timeCodesPerSecond");d={gravity:new $e(h[0]*f,h[1]*f,(h[2]||0)*f),dt:1/g.value,defaultPlaneNormal:Ps.clone()}}return{append:s,canvas:r,canvasWidth:a,canvasHeight:c,simWidth:l>0?a/l:0,simHeight:o,physics:d,physicsSubsteps:rf(ke(t,"machine:catalog")).physics_substeps??1,machineColors:{clear:!s,machineId:n.namespace||"default",tintColor:n.tintColor||null,extrusionColor:n.extrusionColor||null}}}function Gp(i,e){var s,r;if(!e.append){(r=(s=i.getResource("renderSystem"))==null?void 0:s.resetVisuals)==null||r.call(s),i.clear();for(const o of["torqueModeCableLoadTorques","torqueModeCableLoadStiffnesses","torqueModeCableLoadDampings"])i.setResource(o,new Map);i.setResource("sceneGeneration",(i.getResource("sceneGeneration")||0)+1)}e.canvas&&(e.canvas.width=e.canvasWidth,e.canvas.height=e.canvasHeight);let t=i.getResource("machineColors");(!t||typeof t.set!="function")&&(t=new Map,i.setResource("machineColors",t)),e.machineColors.clear&&t.clear(),t.set(e.machineColors.machineId,{tintColor:e.machineColors.tintColor,extrusionColor:e.machineColors.extrusionColor});const n=Math.max(e.physicsSubsteps,e.append?i.getResource("machinePhysicsSubsteps")??1:1);if(i.setResource("machinePhysicsSubsteps",n),Tc(i,i.getResource("physicsSubstepsOverride")??n,{override:!1}),e.physics&&(i.setResource("gravity",e.physics.gravity),i.setResource("dt",e.physics.dt),i.setResource("defaultPlaneNormal",e.physics.defaultPlaneNormal)),!e.append){const o=i.getResource("pauseState");i.setResource("simWidth",e.simWidth),i.setResource("simHeight",e.simHeight),i.setResource("pauseState",new Ep(typeof(o==null?void 0:o.paused)=="boolean"?o.paused:!1)),i.setResource("debugRenderPoints",{}),i.setResource("errorState",new Fd(!1)),i.setResource("grabbedBall",null)}}function Vp(i,e={}){var r,o,a;const t={stage:i.parsedStage.stage,sceneRoot:i.sceneRoot,sceneRootPath:i.sceneRootPath,options:{...e,scenePrimPath:i.scenePrimPath}},n={nameToEntityId:new Map,bodyPrims:[],jointPrims:[],pathPrims:[],rigidBodyPrims:[],entityToRigidBody:new Map,jointEntityMap:new Map,extruder:{prim:null,authoredPos:null,centerPaths:[],tipOffset:null,coldEndOffset:null}};if(t.sceneRoot){const c=Bd(l=>t.stage.GetPrimAtPath(l));for(const l of Od(t.sceneRoot)){(r=ke(l,"apiSchemas"))!=null&&r.includes("CablePathAPI")&&n.pathPrims.push(l),l.type==="definition"&&l.defType==="CableJoint"&&n.jointPrims.push(l),(l.type==="definition"&&(l.defType==="RigidBody"||l.defType==="RigidGroup")||((o=xi(l,"rigidBody:members"))==null?void 0:o.length)>0||((a=xi(l,"rigidGroup:members"))==null?void 0:a.length)>0)&&n.rigidBodyPrims.push(l);const d=ke(l,"ecs:tags")||[];if(d.length===0)continue;const u=`${t.sceneRootPath}/${l.name}`,h=xi(l,"machine:centerSources");if(d.includes("Extruder")||h.length>0){const{position:f}=c(u),g=c(t.sceneRootPath).position,_=m=>m?c(`${u}/${m.name}`).position.clone().subtract(f):null;n.extruder={prim:l,authoredPos:f.clone().subtract(g),centerPaths:h,tipOffset:_($s(l,"Tip")||$s(l,"HotEnd")),coldEndOffset:_($s(l,"ColdEnd")||$s(l,"Bottom"))}}else n.bodyPrims.push({prim:l,readTransform:()=>c(u)})}}const s=[];for(const{prim:c,readTransform:l}of n.bodyPrims){const d=Fp(t,n,c,l);d&&(n.nameToEntityId.set(Fs(t.options.namespace,c.name),null),s.push(d))}return{resources:Hp(t),entities:[...s,c=>Op(c,t,n),...n.jointPrims.map(c=>Bp(t,n,c)),...kp(t,n),c=>zp(c,t,n)],postApply:[c=>{var l;for(const d of c.systems)(l=d.resetAxisMapping)==null||l.call(d)}]}}function Wp(i,e){Gp(i,e.resources);for(const t of e.entities)t(i);for(const t of e.postApply)t(i)}/**
 * @license
 * Copyright 2010-2025 Three.js Authors
 * SPDX-License-Identifier: MIT
 */const Ac="177",Xp=0,vl=1,qp=2,Rh=1,Yp=2,Pn=3,ti=0,Bt=1,ln=2,Kn=0,Ji=1,xl=2,Sl=3,Ml=4,wh=5,pi=100,$p=101,jp=102,Zp=103,Kp=104,Aa=200,Ca=201,Jp=202,Qp=203,Ra=204,wa=205,em=206,tm=207,nm=208,im=209,sm=210,rm=211,om=212,am=213,cm=214,Pa=0,La=1,Ia=2,is=3,Da=4,Na=5,Ua=6,Fa=7,Ph=0,lm=1,um=2,Jn=0,hm=1,dm=2,fm=3,pm=4,mm=5,gm=6,Lh=7,Ih=300,ss=301,rs=302,Oa=303,Ba=304,so=306,ka=1e3,gi=1001,za=1002,jt=1003,_m=1004,Ks=1005,gn=1006,To=1007,_i=1008,xn=1009,Dh=1010,Nh=1011,Os=1012,Cc=1013,bi=1014,_n=1015,Ws=1016,Rc=1017,wc=1018,Bs=1020,Uh=35902,Fh=1021,Oh=1022,hn=1023,ks=1026,zs=1027,Pc=1028,Lc=1029,Bh=1030,Ic=1031,Dc=1033,Nr=33776,Ur=33777,Fr=33778,Or=33779,Ha=35840,Ga=35841,Va=35842,Wa=35843,Xa=36196,qa=37492,Ya=37496,$a=37808,ja=37809,Za=37810,Ka=37811,Ja=37812,Qa=37813,ec=37814,tc=37815,nc=37816,ic=37817,sc=37818,rc=37819,oc=37820,ac=37821,Br=36492,cc=36494,lc=36495,kh=36283,uc=36284,hc=36285,dc=36286,ym=3200,vm=3201,zh=0,xm=1,$n="",Ht="srgb",os="srgb-linear",Yr="linear",ct="srgb",Ci=7680,bl=519,Sm=512,Mm=513,bm=514,Hh=515,Em=516,Tm=517,Am=518,Cm=519,fc=35044,as=35048,El="300 es",Dn=2e3,$r=2001;class us{addEventListener(e,t){this._listeners===void 0&&(this._listeners={});const n=this._listeners;n[e]===void 0&&(n[e]=[]),n[e].indexOf(t)===-1&&n[e].push(t)}hasEventListener(e,t){const n=this._listeners;return n===void 0?!1:n[e]!==void 0&&n[e].indexOf(t)!==-1}removeEventListener(e,t){const n=this._listeners;if(n===void 0)return;const s=n[e];if(s!==void 0){const r=s.indexOf(t);r!==-1&&s.splice(r,1)}}dispatchEvent(e){const t=this._listeners;if(t===void 0)return;const n=t[e.type];if(n!==void 0){e.target=this;const s=n.slice(0);for(let r=0,o=s.length;r<o;r++)s[r].call(this,e);e.target=null}}}const Pt=["00","01","02","03","04","05","06","07","08","09","0a","0b","0c","0d","0e","0f","10","11","12","13","14","15","16","17","18","19","1a","1b","1c","1d","1e","1f","20","21","22","23","24","25","26","27","28","29","2a","2b","2c","2d","2e","2f","30","31","32","33","34","35","36","37","38","39","3a","3b","3c","3d","3e","3f","40","41","42","43","44","45","46","47","48","49","4a","4b","4c","4d","4e","4f","50","51","52","53","54","55","56","57","58","59","5a","5b","5c","5d","5e","5f","60","61","62","63","64","65","66","67","68","69","6a","6b","6c","6d","6e","6f","70","71","72","73","74","75","76","77","78","79","7a","7b","7c","7d","7e","7f","80","81","82","83","84","85","86","87","88","89","8a","8b","8c","8d","8e","8f","90","91","92","93","94","95","96","97","98","99","9a","9b","9c","9d","9e","9f","a0","a1","a2","a3","a4","a5","a6","a7","a8","a9","aa","ab","ac","ad","ae","af","b0","b1","b2","b3","b4","b5","b6","b7","b8","b9","ba","bb","bc","bd","be","bf","c0","c1","c2","c3","c4","c5","c6","c7","c8","c9","ca","cb","cc","cd","ce","cf","d0","d1","d2","d3","d4","d5","d6","d7","d8","d9","da","db","dc","dd","de","df","e0","e1","e2","e3","e4","e5","e6","e7","e8","e9","ea","eb","ec","ed","ee","ef","f0","f1","f2","f3","f4","f5","f6","f7","f8","f9","fa","fb","fc","fd","fe","ff"];let Tl=1234567;const Ls=Math.PI/180,Hs=180/Math.PI;function Un(){const i=Math.random()*4294967295|0,e=Math.random()*4294967295|0,t=Math.random()*4294967295|0,n=Math.random()*4294967295|0;return(Pt[i&255]+Pt[i>>8&255]+Pt[i>>16&255]+Pt[i>>24&255]+"-"+Pt[e&255]+Pt[e>>8&255]+"-"+Pt[e>>16&15|64]+Pt[e>>24&255]+"-"+Pt[t&63|128]+Pt[t>>8&255]+"-"+Pt[t>>16&255]+Pt[t>>24&255]+Pt[n&255]+Pt[n>>8&255]+Pt[n>>16&255]+Pt[n>>24&255]).toLowerCase()}function Ze(i,e,t){return Math.max(e,Math.min(t,i))}function Nc(i,e){return(i%e+e)%e}function Rm(i,e,t,n,s){return n+(i-e)*(s-n)/(t-e)}function wm(i,e,t){return i!==e?(t-i)/(e-i):0}function Is(i,e,t){return(1-t)*i+t*e}function Pm(i,e,t,n){return Is(i,e,1-Math.exp(-t*n))}function Lm(i,e=1){return e-Math.abs(Nc(i,e*2)-e)}function Im(i,e,t){return i<=e?0:i>=t?1:(i=(i-e)/(t-e),i*i*(3-2*i))}function Dm(i,e,t){return i<=e?0:i>=t?1:(i=(i-e)/(t-e),i*i*i*(i*(i*6-15)+10))}function Nm(i,e){return i+Math.floor(Math.random()*(e-i+1))}function Um(i,e){return i+Math.random()*(e-i)}function Fm(i){return i*(.5-Math.random())}function Om(i){i!==void 0&&(Tl=i);let e=Tl+=1831565813;return e=Math.imul(e^e>>>15,e|1),e^=e+Math.imul(e^e>>>7,e|61),((e^e>>>14)>>>0)/4294967296}function Bm(i){return i*Ls}function km(i){return i*Hs}function zm(i){return(i&i-1)===0&&i!==0}function Hm(i){return Math.pow(2,Math.ceil(Math.log(i)/Math.LN2))}function Gm(i){return Math.pow(2,Math.floor(Math.log(i)/Math.LN2))}function Vm(i,e,t,n,s){const r=Math.cos,o=Math.sin,a=r(t/2),c=o(t/2),l=r((e+n)/2),d=o((e+n)/2),u=r((e-n)/2),h=o((e-n)/2),f=r((n-e)/2),g=o((n-e)/2);switch(s){case"XYX":i.set(a*d,c*u,c*h,a*l);break;case"YZY":i.set(c*h,a*d,c*u,a*l);break;case"ZXZ":i.set(c*u,c*h,a*d,a*l);break;case"XZX":i.set(a*d,c*g,c*f,a*l);break;case"YXY":i.set(c*f,a*d,c*g,a*l);break;case"ZYZ":i.set(c*g,c*f,a*d,a*l);break;default:console.warn("THREE.MathUtils: .setQuaternionFromProperEuler() encountered an unknown order: "+s)}}function un(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return i/4294967295;case Uint16Array:return i/65535;case Uint8Array:return i/255;case Int32Array:return Math.max(i/2147483647,-1);case Int16Array:return Math.max(i/32767,-1);case Int8Array:return Math.max(i/127,-1);default:throw new Error("Invalid component type.")}}function ot(i,e){switch(e.constructor){case Float32Array:return i;case Uint32Array:return Math.round(i*4294967295);case Uint16Array:return Math.round(i*65535);case Uint8Array:return Math.round(i*255);case Int32Array:return Math.round(i*2147483647);case Int16Array:return Math.round(i*32767);case Int8Array:return Math.round(i*127);default:throw new Error("Invalid component type.")}}const Qn={DEG2RAD:Ls,RAD2DEG:Hs,generateUUID:Un,clamp:Ze,euclideanModulo:Nc,mapLinear:Rm,inverseLerp:wm,lerp:Is,damp:Pm,pingpong:Lm,smoothstep:Im,smootherstep:Dm,randInt:Nm,randFloat:Um,randFloatSpread:Fm,seededRandom:Om,degToRad:Bm,radToDeg:km,isPowerOfTwo:zm,ceilPowerOfTwo:Hm,floorPowerOfTwo:Gm,setQuaternionFromProperEuler:Vm,normalize:ot,denormalize:un};class Ge{constructor(e=0,t=0){Ge.prototype.isVector2=!0,this.x=e,this.y=t}get width(){return this.x}set width(e){this.x=e}get height(){return this.y}set height(e){this.y=e}set(e,t){return this.x=e,this.y=t,this}setScalar(e){return this.x=e,this.y=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y)}copy(e){return this.x=e.x,this.y=e.y,this}add(e){return this.x+=e.x,this.y+=e.y,this}addScalar(e){return this.x+=e,this.y+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this}subScalar(e){return this.x-=e,this.y-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this}multiply(e){return this.x*=e.x,this.y*=e.y,this}multiplyScalar(e){return this.x*=e,this.y*=e,this}divide(e){return this.x/=e.x,this.y/=e.y,this}divideScalar(e){return this.multiplyScalar(1/e)}applyMatrix3(e){const t=this.x,n=this.y,s=e.elements;return this.x=s[0]*t+s[3]*n+s[6],this.y=s[1]*t+s[4]*n+s[7],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this}clamp(e,t){return this.x=Ze(this.x,e.x,t.x),this.y=Ze(this.y,e.y,t.y),this}clampScalar(e,t){return this.x=Ze(this.x,e,t),this.y=Ze(this.y,e,t),this}clampLength(e,t){const n=this.length();return this.divideScalar(n||1).multiplyScalar(Ze(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this}negate(){return this.x=-this.x,this.y=-this.y,this}dot(e){return this.x*e.x+this.y*e.y}cross(e){return this.x*e.y-this.y*e.x}lengthSq(){return this.x*this.x+this.y*this.y}length(){return Math.sqrt(this.x*this.x+this.y*this.y)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)}normalize(){return this.divideScalar(this.length()||1)}angle(){return Math.atan2(-this.y,-this.x)+Math.PI}angleTo(e){const t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;const n=this.dot(e)/t;return Math.acos(Ze(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){const t=this.x-e.x,n=this.y-e.y;return t*t+n*n}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this}equals(e){return e.x===this.x&&e.y===this.y}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this}rotateAround(e,t){const n=Math.cos(t),s=Math.sin(t),r=this.x-e.x,o=this.y-e.y;return this.x=r*n-o*s+e.x,this.y=r*s+o*n+e.y,this}random(){return this.x=Math.random(),this.y=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y}}class ni{constructor(e=0,t=0,n=0,s=1){this.isQuaternion=!0,this._x=e,this._y=t,this._z=n,this._w=s}static slerpFlat(e,t,n,s,r,o,a){let c=n[s+0],l=n[s+1],d=n[s+2],u=n[s+3];const h=r[o+0],f=r[o+1],g=r[o+2],_=r[o+3];if(a===0){e[t+0]=c,e[t+1]=l,e[t+2]=d,e[t+3]=u;return}if(a===1){e[t+0]=h,e[t+1]=f,e[t+2]=g,e[t+3]=_;return}if(u!==_||c!==h||l!==f||d!==g){let m=1-a;const p=c*h+l*f+d*g+u*_,E=p>=0?1:-1,S=1-p*p;if(S>Number.EPSILON){const A=Math.sqrt(S),T=Math.atan2(A,p*E);m=Math.sin(m*T)/A,a=Math.sin(a*T)/A}const y=a*E;if(c=c*m+h*y,l=l*m+f*y,d=d*m+g*y,u=u*m+_*y,m===1-a){const A=1/Math.sqrt(c*c+l*l+d*d+u*u);c*=A,l*=A,d*=A,u*=A}}e[t]=c,e[t+1]=l,e[t+2]=d,e[t+3]=u}static multiplyQuaternionsFlat(e,t,n,s,r,o){const a=n[s],c=n[s+1],l=n[s+2],d=n[s+3],u=r[o],h=r[o+1],f=r[o+2],g=r[o+3];return e[t]=a*g+d*u+c*f-l*h,e[t+1]=c*g+d*h+l*u-a*f,e[t+2]=l*g+d*f+a*h-c*u,e[t+3]=d*g-a*u-c*h-l*f,e}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get w(){return this._w}set w(e){this._w=e,this._onChangeCallback()}set(e,t,n,s){return this._x=e,this._y=t,this._z=n,this._w=s,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._w)}copy(e){return this._x=e.x,this._y=e.y,this._z=e.z,this._w=e.w,this._onChangeCallback(),this}setFromEuler(e,t=!0){const n=e._x,s=e._y,r=e._z,o=e._order,a=Math.cos,c=Math.sin,l=a(n/2),d=a(s/2),u=a(r/2),h=c(n/2),f=c(s/2),g=c(r/2);switch(o){case"XYZ":this._x=h*d*u+l*f*g,this._y=l*f*u-h*d*g,this._z=l*d*g+h*f*u,this._w=l*d*u-h*f*g;break;case"YXZ":this._x=h*d*u+l*f*g,this._y=l*f*u-h*d*g,this._z=l*d*g-h*f*u,this._w=l*d*u+h*f*g;break;case"ZXY":this._x=h*d*u-l*f*g,this._y=l*f*u+h*d*g,this._z=l*d*g+h*f*u,this._w=l*d*u-h*f*g;break;case"ZYX":this._x=h*d*u-l*f*g,this._y=l*f*u+h*d*g,this._z=l*d*g-h*f*u,this._w=l*d*u+h*f*g;break;case"YZX":this._x=h*d*u+l*f*g,this._y=l*f*u+h*d*g,this._z=l*d*g-h*f*u,this._w=l*d*u-h*f*g;break;case"XZY":this._x=h*d*u-l*f*g,this._y=l*f*u-h*d*g,this._z=l*d*g+h*f*u,this._w=l*d*u+h*f*g;break;default:console.warn("THREE.Quaternion: .setFromEuler() encountered an unknown order: "+o)}return t===!0&&this._onChangeCallback(),this}setFromAxisAngle(e,t){const n=t/2,s=Math.sin(n);return this._x=e.x*s,this._y=e.y*s,this._z=e.z*s,this._w=Math.cos(n),this._onChangeCallback(),this}setFromRotationMatrix(e){const t=e.elements,n=t[0],s=t[4],r=t[8],o=t[1],a=t[5],c=t[9],l=t[2],d=t[6],u=t[10],h=n+a+u;if(h>0){const f=.5/Math.sqrt(h+1);this._w=.25/f,this._x=(d-c)*f,this._y=(r-l)*f,this._z=(o-s)*f}else if(n>a&&n>u){const f=2*Math.sqrt(1+n-a-u);this._w=(d-c)/f,this._x=.25*f,this._y=(s+o)/f,this._z=(r+l)/f}else if(a>u){const f=2*Math.sqrt(1+a-n-u);this._w=(r-l)/f,this._x=(s+o)/f,this._y=.25*f,this._z=(c+d)/f}else{const f=2*Math.sqrt(1+u-n-a);this._w=(o-s)/f,this._x=(r+l)/f,this._y=(c+d)/f,this._z=.25*f}return this._onChangeCallback(),this}setFromUnitVectors(e,t){let n=e.dot(t)+1;return n<Number.EPSILON?(n=0,Math.abs(e.x)>Math.abs(e.z)?(this._x=-e.y,this._y=e.x,this._z=0,this._w=n):(this._x=0,this._y=-e.z,this._z=e.y,this._w=n)):(this._x=e.y*t.z-e.z*t.y,this._y=e.z*t.x-e.x*t.z,this._z=e.x*t.y-e.y*t.x,this._w=n),this.normalize()}angleTo(e){return 2*Math.acos(Math.abs(Ze(this.dot(e),-1,1)))}rotateTowards(e,t){const n=this.angleTo(e);if(n===0)return this;const s=Math.min(1,t/n);return this.slerp(e,s),this}identity(){return this.set(0,0,0,1)}invert(){return this.conjugate()}conjugate(){return this._x*=-1,this._y*=-1,this._z*=-1,this._onChangeCallback(),this}dot(e){return this._x*e._x+this._y*e._y+this._z*e._z+this._w*e._w}lengthSq(){return this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w}length(){return Math.sqrt(this._x*this._x+this._y*this._y+this._z*this._z+this._w*this._w)}normalize(){let e=this.length();return e===0?(this._x=0,this._y=0,this._z=0,this._w=1):(e=1/e,this._x=this._x*e,this._y=this._y*e,this._z=this._z*e,this._w=this._w*e),this._onChangeCallback(),this}multiply(e){return this.multiplyQuaternions(this,e)}premultiply(e){return this.multiplyQuaternions(e,this)}multiplyQuaternions(e,t){const n=e._x,s=e._y,r=e._z,o=e._w,a=t._x,c=t._y,l=t._z,d=t._w;return this._x=n*d+o*a+s*l-r*c,this._y=s*d+o*c+r*a-n*l,this._z=r*d+o*l+n*c-s*a,this._w=o*d-n*a-s*c-r*l,this._onChangeCallback(),this}slerp(e,t){if(t===0)return this;if(t===1)return this.copy(e);const n=this._x,s=this._y,r=this._z,o=this._w;let a=o*e._w+n*e._x+s*e._y+r*e._z;if(a<0?(this._w=-e._w,this._x=-e._x,this._y=-e._y,this._z=-e._z,a=-a):this.copy(e),a>=1)return this._w=o,this._x=n,this._y=s,this._z=r,this;const c=1-a*a;if(c<=Number.EPSILON){const f=1-t;return this._w=f*o+t*this._w,this._x=f*n+t*this._x,this._y=f*s+t*this._y,this._z=f*r+t*this._z,this.normalize(),this}const l=Math.sqrt(c),d=Math.atan2(l,a),u=Math.sin((1-t)*d)/l,h=Math.sin(t*d)/l;return this._w=o*u+this._w*h,this._x=n*u+this._x*h,this._y=s*u+this._y*h,this._z=r*u+this._z*h,this._onChangeCallback(),this}slerpQuaternions(e,t,n){return this.copy(e).slerp(t,n)}random(){const e=2*Math.PI*Math.random(),t=2*Math.PI*Math.random(),n=Math.random(),s=Math.sqrt(1-n),r=Math.sqrt(n);return this.set(s*Math.sin(e),s*Math.cos(e),r*Math.sin(t),r*Math.cos(t))}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._w===this._w}fromArray(e,t=0){return this._x=e[t],this._y=e[t+1],this._z=e[t+2],this._w=e[t+3],this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._w,e}fromBufferAttribute(e,t){return this._x=e.getX(t),this._y=e.getY(t),this._z=e.getZ(t),this._w=e.getW(t),this._onChangeCallback(),this}toJSON(){return this.toArray()}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._w}}class B{constructor(e=0,t=0,n=0){B.prototype.isVector3=!0,this.x=e,this.y=t,this.z=n}set(e,t,n){return n===void 0&&(n=this.z),this.x=e,this.y=t,this.z=n,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this}multiplyVectors(e,t){return this.x=e.x*t.x,this.y=e.y*t.y,this.z=e.z*t.z,this}applyEuler(e){return this.applyQuaternion(Al.setFromEuler(e))}applyAxisAngle(e,t){return this.applyQuaternion(Al.setFromAxisAngle(e,t))}applyMatrix3(e){const t=this.x,n=this.y,s=this.z,r=e.elements;return this.x=r[0]*t+r[3]*n+r[6]*s,this.y=r[1]*t+r[4]*n+r[7]*s,this.z=r[2]*t+r[5]*n+r[8]*s,this}applyNormalMatrix(e){return this.applyMatrix3(e).normalize()}applyMatrix4(e){const t=this.x,n=this.y,s=this.z,r=e.elements,o=1/(r[3]*t+r[7]*n+r[11]*s+r[15]);return this.x=(r[0]*t+r[4]*n+r[8]*s+r[12])*o,this.y=(r[1]*t+r[5]*n+r[9]*s+r[13])*o,this.z=(r[2]*t+r[6]*n+r[10]*s+r[14])*o,this}applyQuaternion(e){const t=this.x,n=this.y,s=this.z,r=e.x,o=e.y,a=e.z,c=e.w,l=2*(o*s-a*n),d=2*(a*t-r*s),u=2*(r*n-o*t);return this.x=t+c*l+o*u-a*d,this.y=n+c*d+a*l-r*u,this.z=s+c*u+r*d-o*l,this}project(e){return this.applyMatrix4(e.matrixWorldInverse).applyMatrix4(e.projectionMatrix)}unproject(e){return this.applyMatrix4(e.projectionMatrixInverse).applyMatrix4(e.matrixWorld)}transformDirection(e){const t=this.x,n=this.y,s=this.z,r=e.elements;return this.x=r[0]*t+r[4]*n+r[8]*s,this.y=r[1]*t+r[5]*n+r[9]*s,this.z=r[2]*t+r[6]*n+r[10]*s,this.normalize()}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this}divideScalar(e){return this.multiplyScalar(1/e)}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this}clamp(e,t){return this.x=Ze(this.x,e.x,t.x),this.y=Ze(this.y,e.y,t.y),this.z=Ze(this.z,e.z,t.z),this}clampScalar(e,t){return this.x=Ze(this.x,e,t),this.y=Ze(this.y,e,t),this.z=Ze(this.z,e,t),this}clampLength(e,t){const n=this.length();return this.divideScalar(n||1).multiplyScalar(Ze(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this}cross(e){return this.crossVectors(this,e)}crossVectors(e,t){const n=e.x,s=e.y,r=e.z,o=t.x,a=t.y,c=t.z;return this.x=s*c-r*a,this.y=r*o-n*c,this.z=n*a-s*o,this}projectOnVector(e){const t=e.lengthSq();if(t===0)return this.set(0,0,0);const n=e.dot(this)/t;return this.copy(e).multiplyScalar(n)}projectOnPlane(e){return Ao.copy(this).projectOnVector(e),this.sub(Ao)}reflect(e){return this.sub(Ao.copy(e).multiplyScalar(2*this.dot(e)))}angleTo(e){const t=Math.sqrt(this.lengthSq()*e.lengthSq());if(t===0)return Math.PI/2;const n=this.dot(e)/t;return Math.acos(Ze(n,-1,1))}distanceTo(e){return Math.sqrt(this.distanceToSquared(e))}distanceToSquared(e){const t=this.x-e.x,n=this.y-e.y,s=this.z-e.z;return t*t+n*n+s*s}manhattanDistanceTo(e){return Math.abs(this.x-e.x)+Math.abs(this.y-e.y)+Math.abs(this.z-e.z)}setFromSpherical(e){return this.setFromSphericalCoords(e.radius,e.phi,e.theta)}setFromSphericalCoords(e,t,n){const s=Math.sin(t)*e;return this.x=s*Math.sin(n),this.y=Math.cos(t)*e,this.z=s*Math.cos(n),this}setFromCylindrical(e){return this.setFromCylindricalCoords(e.radius,e.theta,e.y)}setFromCylindricalCoords(e,t,n){return this.x=e*Math.sin(t),this.y=n,this.z=e*Math.cos(t),this}setFromMatrixPosition(e){const t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this}setFromMatrixScale(e){const t=this.setFromMatrixColumn(e,0).length(),n=this.setFromMatrixColumn(e,1).length(),s=this.setFromMatrixColumn(e,2).length();return this.x=t,this.y=n,this.z=s,this}setFromMatrixColumn(e,t){return this.fromArray(e.elements,t*4)}setFromMatrix3Column(e,t){return this.fromArray(e.elements,t*3)}setFromEuler(e){return this.x=e._x,this.y=e._y,this.z=e._z,this}setFromColor(e){return this.x=e.r,this.y=e.g,this.z=e.b,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this}randomDirection(){const e=Math.random()*Math.PI*2,t=Math.random()*2-1,n=Math.sqrt(1-t*t);return this.x=n*Math.cos(e),this.y=t,this.z=n*Math.sin(e),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z}}const Ao=new B,Al=new ni;class Ve{constructor(e,t,n,s,r,o,a,c,l){Ve.prototype.isMatrix3=!0,this.elements=[1,0,0,0,1,0,0,0,1],e!==void 0&&this.set(e,t,n,s,r,o,a,c,l)}set(e,t,n,s,r,o,a,c,l){const d=this.elements;return d[0]=e,d[1]=s,d[2]=a,d[3]=t,d[4]=r,d[5]=c,d[6]=n,d[7]=o,d[8]=l,this}identity(){return this.set(1,0,0,0,1,0,0,0,1),this}copy(e){const t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],this}extractBasis(e,t,n){return e.setFromMatrix3Column(this,0),t.setFromMatrix3Column(this,1),n.setFromMatrix3Column(this,2),this}setFromMatrix4(e){const t=e.elements;return this.set(t[0],t[4],t[8],t[1],t[5],t[9],t[2],t[6],t[10]),this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){const n=e.elements,s=t.elements,r=this.elements,o=n[0],a=n[3],c=n[6],l=n[1],d=n[4],u=n[7],h=n[2],f=n[5],g=n[8],_=s[0],m=s[3],p=s[6],E=s[1],S=s[4],y=s[7],A=s[2],T=s[5],C=s[8];return r[0]=o*_+a*E+c*A,r[3]=o*m+a*S+c*T,r[6]=o*p+a*y+c*C,r[1]=l*_+d*E+u*A,r[4]=l*m+d*S+u*T,r[7]=l*p+d*y+u*C,r[2]=h*_+f*E+g*A,r[5]=h*m+f*S+g*T,r[8]=h*p+f*y+g*C,this}multiplyScalar(e){const t=this.elements;return t[0]*=e,t[3]*=e,t[6]*=e,t[1]*=e,t[4]*=e,t[7]*=e,t[2]*=e,t[5]*=e,t[8]*=e,this}determinant(){const e=this.elements,t=e[0],n=e[1],s=e[2],r=e[3],o=e[4],a=e[5],c=e[6],l=e[7],d=e[8];return t*o*d-t*a*l-n*r*d+n*a*c+s*r*l-s*o*c}invert(){const e=this.elements,t=e[0],n=e[1],s=e[2],r=e[3],o=e[4],a=e[5],c=e[6],l=e[7],d=e[8],u=d*o-a*l,h=a*c-d*r,f=l*r-o*c,g=t*u+n*h+s*f;if(g===0)return this.set(0,0,0,0,0,0,0,0,0);const _=1/g;return e[0]=u*_,e[1]=(s*l-d*n)*_,e[2]=(a*n-s*o)*_,e[3]=h*_,e[4]=(d*t-s*c)*_,e[5]=(s*r-a*t)*_,e[6]=f*_,e[7]=(n*c-l*t)*_,e[8]=(o*t-n*r)*_,this}transpose(){let e;const t=this.elements;return e=t[1],t[1]=t[3],t[3]=e,e=t[2],t[2]=t[6],t[6]=e,e=t[5],t[5]=t[7],t[7]=e,this}getNormalMatrix(e){return this.setFromMatrix4(e).invert().transpose()}transposeIntoArray(e){const t=this.elements;return e[0]=t[0],e[1]=t[3],e[2]=t[6],e[3]=t[1],e[4]=t[4],e[5]=t[7],e[6]=t[2],e[7]=t[5],e[8]=t[8],this}setUvTransform(e,t,n,s,r,o,a){const c=Math.cos(r),l=Math.sin(r);return this.set(n*c,n*l,-n*(c*o+l*a)+o+e,-s*l,s*c,-s*(-l*o+c*a)+a+t,0,0,1),this}scale(e,t){return this.premultiply(Co.makeScale(e,t)),this}rotate(e){return this.premultiply(Co.makeRotation(-e)),this}translate(e,t){return this.premultiply(Co.makeTranslation(e,t)),this}makeTranslation(e,t){return e.isVector2?this.set(1,0,e.x,0,1,e.y,0,0,1):this.set(1,0,e,0,1,t,0,0,1),this}makeRotation(e){const t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,n,t,0,0,0,1),this}makeScale(e,t){return this.set(e,0,0,0,t,0,0,0,1),this}equals(e){const t=this.elements,n=e.elements;for(let s=0;s<9;s++)if(t[s]!==n[s])return!1;return!0}fromArray(e,t=0){for(let n=0;n<9;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){const n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e}clone(){return new this.constructor().fromArray(this.elements)}}const Co=new Ve;function Gh(i){for(let e=i.length-1;e>=0;--e)if(i[e]>=65535)return!0;return!1}function jr(i){return document.createElementNS("http://www.w3.org/1999/xhtml",i)}function Wm(){const i=jr("canvas");return i.style.display="block",i}const Cl={};function Qi(i){i in Cl||(Cl[i]=!0,console.warn(i))}function Xm(i,e,t){return new Promise(function(n,s){function r(){switch(i.clientWaitSync(e,i.SYNC_FLUSH_COMMANDS_BIT,0)){case i.WAIT_FAILED:s();break;case i.TIMEOUT_EXPIRED:setTimeout(r,t);break;default:n()}}setTimeout(r,t)})}function qm(i){const e=i.elements;e[2]=.5*e[2]+.5*e[3],e[6]=.5*e[6]+.5*e[7],e[10]=.5*e[10]+.5*e[11],e[14]=.5*e[14]+.5*e[15]}function Ym(i){const e=i.elements;e[11]===-1?(e[10]=-e[10]-1,e[14]=-e[14]):(e[10]=-e[10],e[14]=-e[14]+1)}const Rl=new Ve().set(.4123908,.3575843,.1804808,.212639,.7151687,.0721923,.0193308,.1191948,.9505322),wl=new Ve().set(3.2409699,-1.5373832,-.4986108,-.9692436,1.8759675,.0415551,.0556301,-.203977,1.0569715);function $m(){const i={enabled:!0,workingColorSpace:os,spaces:{},convert:function(s,r,o){return this.enabled===!1||r===o||!r||!o||(this.spaces[r].transfer===ct&&(s.r=Fn(s.r),s.g=Fn(s.g),s.b=Fn(s.b)),this.spaces[r].primaries!==this.spaces[o].primaries&&(s.applyMatrix3(this.spaces[r].toXYZ),s.applyMatrix3(this.spaces[o].fromXYZ)),this.spaces[o].transfer===ct&&(s.r=es(s.r),s.g=es(s.g),s.b=es(s.b))),s},workingToColorSpace:function(s,r){return this.convert(s,this.workingColorSpace,r)},colorSpaceToWorking:function(s,r){return this.convert(s,r,this.workingColorSpace)},getPrimaries:function(s){return this.spaces[s].primaries},getTransfer:function(s){return s===$n?Yr:this.spaces[s].transfer},getLuminanceCoefficients:function(s,r=this.workingColorSpace){return s.fromArray(this.spaces[r].luminanceCoefficients)},define:function(s){Object.assign(this.spaces,s)},_getMatrix:function(s,r,o){return s.copy(this.spaces[r].toXYZ).multiply(this.spaces[o].fromXYZ)},_getDrawingBufferColorSpace:function(s){return this.spaces[s].outputColorSpaceConfig.drawingBufferColorSpace},_getUnpackColorSpace:function(s=this.workingColorSpace){return this.spaces[s].workingColorSpaceConfig.unpackColorSpace},fromWorkingColorSpace:function(s,r){return Qi("THREE.ColorManagement: .fromWorkingColorSpace() has been renamed to .workingToColorSpace()."),i.workingToColorSpace(s,r)},toWorkingColorSpace:function(s,r){return Qi("THREE.ColorManagement: .toWorkingColorSpace() has been renamed to .colorSpaceToWorking()."),i.colorSpaceToWorking(s,r)}},e=[.64,.33,.3,.6,.15,.06],t=[.2126,.7152,.0722],n=[.3127,.329];return i.define({[os]:{primaries:e,whitePoint:n,transfer:Yr,toXYZ:Rl,fromXYZ:wl,luminanceCoefficients:t,workingColorSpaceConfig:{unpackColorSpace:Ht},outputColorSpaceConfig:{drawingBufferColorSpace:Ht}},[Ht]:{primaries:e,whitePoint:n,transfer:ct,toXYZ:Rl,fromXYZ:wl,luminanceCoefficients:t,outputColorSpaceConfig:{drawingBufferColorSpace:Ht}}}),i}const tt=$m();function Fn(i){return i<.04045?i*.0773993808:Math.pow(i*.9478672986+.0521327014,2.4)}function es(i){return i<.0031308?i*12.92:1.055*Math.pow(i,.41666)-.055}let Ri;class jm{static getDataURL(e,t="image/png"){if(/^data:/i.test(e.src)||typeof HTMLCanvasElement>"u")return e.src;let n;if(e instanceof HTMLCanvasElement)n=e;else{Ri===void 0&&(Ri=jr("canvas")),Ri.width=e.width,Ri.height=e.height;const s=Ri.getContext("2d");e instanceof ImageData?s.putImageData(e,0,0):s.drawImage(e,0,0,e.width,e.height),n=Ri}return n.toDataURL(t)}static sRGBToLinear(e){if(typeof HTMLImageElement<"u"&&e instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&e instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&e instanceof ImageBitmap){const t=jr("canvas");t.width=e.width,t.height=e.height;const n=t.getContext("2d");n.drawImage(e,0,0,e.width,e.height);const s=n.getImageData(0,0,e.width,e.height),r=s.data;for(let o=0;o<r.length;o++)r[o]=Fn(r[o]/255)*255;return n.putImageData(s,0,0),t}else if(e.data){const t=e.data.slice(0);for(let n=0;n<t.length;n++)t instanceof Uint8Array||t instanceof Uint8ClampedArray?t[n]=Math.floor(Fn(t[n]/255)*255):t[n]=Fn(t[n]);return{data:t,width:e.width,height:e.height}}else return console.warn("THREE.ImageUtils.sRGBToLinear(): Unsupported image type. No color space conversion applied."),e}}let Zm=0;class Uc{constructor(e=null){this.isSource=!0,Object.defineProperty(this,"id",{value:Zm++}),this.uuid=Un(),this.data=e,this.dataReady=!0,this.version=0}getSize(e){const t=this.data;return t instanceof HTMLVideoElement?e.set(t.videoWidth,t.videoHeight):t!==null?e.set(t.width,t.height,t.depth||0):e.set(0,0,0),e}set needsUpdate(e){e===!0&&this.version++}toJSON(e){const t=e===void 0||typeof e=="string";if(!t&&e.images[this.uuid]!==void 0)return e.images[this.uuid];const n={uuid:this.uuid,url:""},s=this.data;if(s!==null){let r;if(Array.isArray(s)){r=[];for(let o=0,a=s.length;o<a;o++)s[o].isDataTexture?r.push(Ro(s[o].image)):r.push(Ro(s[o]))}else r=Ro(s);n.url=r}return t||(e.images[this.uuid]=n),n}}function Ro(i){return typeof HTMLImageElement<"u"&&i instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&i instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&i instanceof ImageBitmap?jm.getDataURL(i):i.data?{data:Array.from(i.data),width:i.width,height:i.height,type:i.data.constructor.name}:(console.warn("THREE.Texture: Unable to serialize Texture."),{})}let Km=0;const wo=new B;class Dt extends us{constructor(e=Dt.DEFAULT_IMAGE,t=Dt.DEFAULT_MAPPING,n=gi,s=gi,r=gn,o=_i,a=hn,c=xn,l=Dt.DEFAULT_ANISOTROPY,d=$n){super(),this.isTexture=!0,Object.defineProperty(this,"id",{value:Km++}),this.uuid=Un(),this.name="",this.source=new Uc(e),this.mipmaps=[],this.mapping=t,this.channel=0,this.wrapS=n,this.wrapT=s,this.magFilter=r,this.minFilter=o,this.anisotropy=l,this.format=a,this.internalFormat=null,this.type=c,this.offset=new Ge(0,0),this.repeat=new Ge(1,1),this.center=new Ge(0,0),this.rotation=0,this.matrixAutoUpdate=!0,this.matrix=new Ve,this.generateMipmaps=!0,this.premultiplyAlpha=!1,this.flipY=!0,this.unpackAlignment=4,this.colorSpace=d,this.userData={},this.updateRanges=[],this.version=0,this.onUpdate=null,this.renderTarget=null,this.isRenderTargetTexture=!1,this.isArrayTexture=!!(e&&e.depth&&e.depth>1),this.pmremVersion=0}get width(){return this.source.getSize(wo).x}get height(){return this.source.getSize(wo).y}get depth(){return this.source.getSize(wo).z}get image(){return this.source.data}set image(e=null){this.source.data=e}updateMatrix(){this.matrix.setUvTransform(this.offset.x,this.offset.y,this.repeat.x,this.repeat.y,this.rotation,this.center.x,this.center.y)}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}clone(){return new this.constructor().copy(this)}copy(e){return this.name=e.name,this.source=e.source,this.mipmaps=e.mipmaps.slice(0),this.mapping=e.mapping,this.channel=e.channel,this.wrapS=e.wrapS,this.wrapT=e.wrapT,this.magFilter=e.magFilter,this.minFilter=e.minFilter,this.anisotropy=e.anisotropy,this.format=e.format,this.internalFormat=e.internalFormat,this.type=e.type,this.offset.copy(e.offset),this.repeat.copy(e.repeat),this.center.copy(e.center),this.rotation=e.rotation,this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrix.copy(e.matrix),this.generateMipmaps=e.generateMipmaps,this.premultiplyAlpha=e.premultiplyAlpha,this.flipY=e.flipY,this.unpackAlignment=e.unpackAlignment,this.colorSpace=e.colorSpace,this.renderTarget=e.renderTarget,this.isRenderTargetTexture=e.isRenderTargetTexture,this.isArrayTexture=e.isArrayTexture,this.userData=JSON.parse(JSON.stringify(e.userData)),this.needsUpdate=!0,this}setValues(e){for(const t in e){const n=e[t];if(n===void 0){console.warn(`THREE.Texture.setValues(): parameter '${t}' has value of undefined.`);continue}const s=this[t];if(s===void 0){console.warn(`THREE.Texture.setValues(): property '${t}' does not exist.`);continue}s&&n&&s.isVector2&&n.isVector2||s&&n&&s.isVector3&&n.isVector3||s&&n&&s.isMatrix3&&n.isMatrix3?s.copy(n):this[t]=n}}toJSON(e){const t=e===void 0||typeof e=="string";if(!t&&e.textures[this.uuid]!==void 0)return e.textures[this.uuid];const n={metadata:{version:4.7,type:"Texture",generator:"Texture.toJSON"},uuid:this.uuid,name:this.name,image:this.source.toJSON(e).uuid,mapping:this.mapping,channel:this.channel,repeat:[this.repeat.x,this.repeat.y],offset:[this.offset.x,this.offset.y],center:[this.center.x,this.center.y],rotation:this.rotation,wrap:[this.wrapS,this.wrapT],format:this.format,internalFormat:this.internalFormat,type:this.type,colorSpace:this.colorSpace,minFilter:this.minFilter,magFilter:this.magFilter,anisotropy:this.anisotropy,flipY:this.flipY,generateMipmaps:this.generateMipmaps,premultiplyAlpha:this.premultiplyAlpha,unpackAlignment:this.unpackAlignment};return Object.keys(this.userData).length>0&&(n.userData=this.userData),t||(e.textures[this.uuid]=n),n}dispose(){this.dispatchEvent({type:"dispose"})}transformUv(e){if(this.mapping!==Ih)return e;if(e.applyMatrix3(this.matrix),e.x<0||e.x>1)switch(this.wrapS){case ka:e.x=e.x-Math.floor(e.x);break;case gi:e.x=e.x<0?0:1;break;case za:Math.abs(Math.floor(e.x)%2)===1?e.x=Math.ceil(e.x)-e.x:e.x=e.x-Math.floor(e.x);break}if(e.y<0||e.y>1)switch(this.wrapT){case ka:e.y=e.y-Math.floor(e.y);break;case gi:e.y=e.y<0?0:1;break;case za:Math.abs(Math.floor(e.y)%2)===1?e.y=Math.ceil(e.y)-e.y:e.y=e.y-Math.floor(e.y);break}return this.flipY&&(e.y=1-e.y),e}set needsUpdate(e){e===!0&&(this.version++,this.source.needsUpdate=!0)}set needsPMREMUpdate(e){e===!0&&this.pmremVersion++}}Dt.DEFAULT_IMAGE=null;Dt.DEFAULT_MAPPING=Ih;Dt.DEFAULT_ANISOTROPY=1;class lt{constructor(e=0,t=0,n=0,s=1){lt.prototype.isVector4=!0,this.x=e,this.y=t,this.z=n,this.w=s}get width(){return this.z}set width(e){this.z=e}get height(){return this.w}set height(e){this.w=e}set(e,t,n,s){return this.x=e,this.y=t,this.z=n,this.w=s,this}setScalar(e){return this.x=e,this.y=e,this.z=e,this.w=e,this}setX(e){return this.x=e,this}setY(e){return this.y=e,this}setZ(e){return this.z=e,this}setW(e){return this.w=e,this}setComponent(e,t){switch(e){case 0:this.x=t;break;case 1:this.y=t;break;case 2:this.z=t;break;case 3:this.w=t;break;default:throw new Error("index is out of range: "+e)}return this}getComponent(e){switch(e){case 0:return this.x;case 1:return this.y;case 2:return this.z;case 3:return this.w;default:throw new Error("index is out of range: "+e)}}clone(){return new this.constructor(this.x,this.y,this.z,this.w)}copy(e){return this.x=e.x,this.y=e.y,this.z=e.z,this.w=e.w!==void 0?e.w:1,this}add(e){return this.x+=e.x,this.y+=e.y,this.z+=e.z,this.w+=e.w,this}addScalar(e){return this.x+=e,this.y+=e,this.z+=e,this.w+=e,this}addVectors(e,t){return this.x=e.x+t.x,this.y=e.y+t.y,this.z=e.z+t.z,this.w=e.w+t.w,this}addScaledVector(e,t){return this.x+=e.x*t,this.y+=e.y*t,this.z+=e.z*t,this.w+=e.w*t,this}sub(e){return this.x-=e.x,this.y-=e.y,this.z-=e.z,this.w-=e.w,this}subScalar(e){return this.x-=e,this.y-=e,this.z-=e,this.w-=e,this}subVectors(e,t){return this.x=e.x-t.x,this.y=e.y-t.y,this.z=e.z-t.z,this.w=e.w-t.w,this}multiply(e){return this.x*=e.x,this.y*=e.y,this.z*=e.z,this.w*=e.w,this}multiplyScalar(e){return this.x*=e,this.y*=e,this.z*=e,this.w*=e,this}applyMatrix4(e){const t=this.x,n=this.y,s=this.z,r=this.w,o=e.elements;return this.x=o[0]*t+o[4]*n+o[8]*s+o[12]*r,this.y=o[1]*t+o[5]*n+o[9]*s+o[13]*r,this.z=o[2]*t+o[6]*n+o[10]*s+o[14]*r,this.w=o[3]*t+o[7]*n+o[11]*s+o[15]*r,this}divide(e){return this.x/=e.x,this.y/=e.y,this.z/=e.z,this.w/=e.w,this}divideScalar(e){return this.multiplyScalar(1/e)}setAxisAngleFromQuaternion(e){this.w=2*Math.acos(e.w);const t=Math.sqrt(1-e.w*e.w);return t<1e-4?(this.x=1,this.y=0,this.z=0):(this.x=e.x/t,this.y=e.y/t,this.z=e.z/t),this}setAxisAngleFromRotationMatrix(e){let t,n,s,r;const c=e.elements,l=c[0],d=c[4],u=c[8],h=c[1],f=c[5],g=c[9],_=c[2],m=c[6],p=c[10];if(Math.abs(d-h)<.01&&Math.abs(u-_)<.01&&Math.abs(g-m)<.01){if(Math.abs(d+h)<.1&&Math.abs(u+_)<.1&&Math.abs(g+m)<.1&&Math.abs(l+f+p-3)<.1)return this.set(1,0,0,0),this;t=Math.PI;const S=(l+1)/2,y=(f+1)/2,A=(p+1)/2,T=(d+h)/4,C=(u+_)/4,I=(g+m)/4;return S>y&&S>A?S<.01?(n=0,s=.707106781,r=.707106781):(n=Math.sqrt(S),s=T/n,r=C/n):y>A?y<.01?(n=.707106781,s=0,r=.707106781):(s=Math.sqrt(y),n=T/s,r=I/s):A<.01?(n=.707106781,s=.707106781,r=0):(r=Math.sqrt(A),n=C/r,s=I/r),this.set(n,s,r,t),this}let E=Math.sqrt((m-g)*(m-g)+(u-_)*(u-_)+(h-d)*(h-d));return Math.abs(E)<.001&&(E=1),this.x=(m-g)/E,this.y=(u-_)/E,this.z=(h-d)/E,this.w=Math.acos((l+f+p-1)/2),this}setFromMatrixPosition(e){const t=e.elements;return this.x=t[12],this.y=t[13],this.z=t[14],this.w=t[15],this}min(e){return this.x=Math.min(this.x,e.x),this.y=Math.min(this.y,e.y),this.z=Math.min(this.z,e.z),this.w=Math.min(this.w,e.w),this}max(e){return this.x=Math.max(this.x,e.x),this.y=Math.max(this.y,e.y),this.z=Math.max(this.z,e.z),this.w=Math.max(this.w,e.w),this}clamp(e,t){return this.x=Ze(this.x,e.x,t.x),this.y=Ze(this.y,e.y,t.y),this.z=Ze(this.z,e.z,t.z),this.w=Ze(this.w,e.w,t.w),this}clampScalar(e,t){return this.x=Ze(this.x,e,t),this.y=Ze(this.y,e,t),this.z=Ze(this.z,e,t),this.w=Ze(this.w,e,t),this}clampLength(e,t){const n=this.length();return this.divideScalar(n||1).multiplyScalar(Ze(n,e,t))}floor(){return this.x=Math.floor(this.x),this.y=Math.floor(this.y),this.z=Math.floor(this.z),this.w=Math.floor(this.w),this}ceil(){return this.x=Math.ceil(this.x),this.y=Math.ceil(this.y),this.z=Math.ceil(this.z),this.w=Math.ceil(this.w),this}round(){return this.x=Math.round(this.x),this.y=Math.round(this.y),this.z=Math.round(this.z),this.w=Math.round(this.w),this}roundToZero(){return this.x=Math.trunc(this.x),this.y=Math.trunc(this.y),this.z=Math.trunc(this.z),this.w=Math.trunc(this.w),this}negate(){return this.x=-this.x,this.y=-this.y,this.z=-this.z,this.w=-this.w,this}dot(e){return this.x*e.x+this.y*e.y+this.z*e.z+this.w*e.w}lengthSq(){return this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w}length(){return Math.sqrt(this.x*this.x+this.y*this.y+this.z*this.z+this.w*this.w)}manhattanLength(){return Math.abs(this.x)+Math.abs(this.y)+Math.abs(this.z)+Math.abs(this.w)}normalize(){return this.divideScalar(this.length()||1)}setLength(e){return this.normalize().multiplyScalar(e)}lerp(e,t){return this.x+=(e.x-this.x)*t,this.y+=(e.y-this.y)*t,this.z+=(e.z-this.z)*t,this.w+=(e.w-this.w)*t,this}lerpVectors(e,t,n){return this.x=e.x+(t.x-e.x)*n,this.y=e.y+(t.y-e.y)*n,this.z=e.z+(t.z-e.z)*n,this.w=e.w+(t.w-e.w)*n,this}equals(e){return e.x===this.x&&e.y===this.y&&e.z===this.z&&e.w===this.w}fromArray(e,t=0){return this.x=e[t],this.y=e[t+1],this.z=e[t+2],this.w=e[t+3],this}toArray(e=[],t=0){return e[t]=this.x,e[t+1]=this.y,e[t+2]=this.z,e[t+3]=this.w,e}fromBufferAttribute(e,t){return this.x=e.getX(t),this.y=e.getY(t),this.z=e.getZ(t),this.w=e.getW(t),this}random(){return this.x=Math.random(),this.y=Math.random(),this.z=Math.random(),this.w=Math.random(),this}*[Symbol.iterator](){yield this.x,yield this.y,yield this.z,yield this.w}}class Jm extends us{constructor(e=1,t=1,n={}){super(),n=Object.assign({generateMipmaps:!1,internalFormat:null,minFilter:gn,depthBuffer:!0,stencilBuffer:!1,resolveDepthBuffer:!0,resolveStencilBuffer:!0,depthTexture:null,samples:0,count:1,depth:1,multiview:!1},n),this.isRenderTarget=!0,this.width=e,this.height=t,this.depth=n.depth,this.scissor=new lt(0,0,e,t),this.scissorTest=!1,this.viewport=new lt(0,0,e,t);const s={width:e,height:t,depth:n.depth},r=new Dt(s);this.textures=[];const o=n.count;for(let a=0;a<o;a++)this.textures[a]=r.clone(),this.textures[a].isRenderTargetTexture=!0,this.textures[a].renderTarget=this;this._setTextureOptions(n),this.depthBuffer=n.depthBuffer,this.stencilBuffer=n.stencilBuffer,this.resolveDepthBuffer=n.resolveDepthBuffer,this.resolveStencilBuffer=n.resolveStencilBuffer,this._depthTexture=null,this.depthTexture=n.depthTexture,this.samples=n.samples,this.multiview=n.multiview}_setTextureOptions(e={}){const t={minFilter:gn,generateMipmaps:!1,flipY:!1,internalFormat:null};e.mapping!==void 0&&(t.mapping=e.mapping),e.wrapS!==void 0&&(t.wrapS=e.wrapS),e.wrapT!==void 0&&(t.wrapT=e.wrapT),e.wrapR!==void 0&&(t.wrapR=e.wrapR),e.magFilter!==void 0&&(t.magFilter=e.magFilter),e.minFilter!==void 0&&(t.minFilter=e.minFilter),e.format!==void 0&&(t.format=e.format),e.type!==void 0&&(t.type=e.type),e.anisotropy!==void 0&&(t.anisotropy=e.anisotropy),e.colorSpace!==void 0&&(t.colorSpace=e.colorSpace),e.flipY!==void 0&&(t.flipY=e.flipY),e.generateMipmaps!==void 0&&(t.generateMipmaps=e.generateMipmaps),e.internalFormat!==void 0&&(t.internalFormat=e.internalFormat);for(let n=0;n<this.textures.length;n++)this.textures[n].setValues(t)}get texture(){return this.textures[0]}set texture(e){this.textures[0]=e}set depthTexture(e){this._depthTexture!==null&&(this._depthTexture.renderTarget=null),e!==null&&(e.renderTarget=this),this._depthTexture=e}get depthTexture(){return this._depthTexture}setSize(e,t,n=1){if(this.width!==e||this.height!==t||this.depth!==n){this.width=e,this.height=t,this.depth=n;for(let s=0,r=this.textures.length;s<r;s++)this.textures[s].image.width=e,this.textures[s].image.height=t,this.textures[s].image.depth=n,this.textures[s].isArrayTexture=this.textures[s].image.depth>1;this.dispose()}this.viewport.set(0,0,e,t),this.scissor.set(0,0,e,t)}clone(){return new this.constructor().copy(this)}copy(e){this.width=e.width,this.height=e.height,this.depth=e.depth,this.scissor.copy(e.scissor),this.scissorTest=e.scissorTest,this.viewport.copy(e.viewport),this.textures.length=0;for(let t=0,n=e.textures.length;t<n;t++){this.textures[t]=e.textures[t].clone(),this.textures[t].isRenderTargetTexture=!0,this.textures[t].renderTarget=this;const s=Object.assign({},e.textures[t].image);this.textures[t].source=new Uc(s)}return this.depthBuffer=e.depthBuffer,this.stencilBuffer=e.stencilBuffer,this.resolveDepthBuffer=e.resolveDepthBuffer,this.resolveStencilBuffer=e.resolveStencilBuffer,e.depthTexture!==null&&(this.depthTexture=e.depthTexture.clone()),this.samples=e.samples,this}dispose(){this.dispatchEvent({type:"dispose"})}}class Ei extends Jm{constructor(e=1,t=1,n={}){super(e,t,n),this.isWebGLRenderTarget=!0}}class Vh extends Dt{constructor(e=null,t=1,n=1,s=1){super(null),this.isDataArrayTexture=!0,this.image={data:e,width:t,height:n,depth:s},this.magFilter=jt,this.minFilter=jt,this.wrapR=gi,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1,this.layerUpdates=new Set}addLayerUpdate(e){this.layerUpdates.add(e)}clearLayerUpdates(){this.layerUpdates.clear()}}class Qm extends Dt{constructor(e=null,t=1,n=1,s=1){super(null),this.isData3DTexture=!0,this.image={data:e,width:t,height:n,depth:s},this.magFilter=jt,this.minFilter=jt,this.wrapR=gi,this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}}class bn{constructor(e=new B(1/0,1/0,1/0),t=new B(-1/0,-1/0,-1/0)){this.isBox3=!0,this.min=e,this.max=t}set(e,t){return this.min.copy(e),this.max.copy(t),this}setFromArray(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t+=3)this.expandByPoint(rn.fromArray(e,t));return this}setFromBufferAttribute(e){this.makeEmpty();for(let t=0,n=e.count;t<n;t++)this.expandByPoint(rn.fromBufferAttribute(e,t));return this}setFromPoints(e){this.makeEmpty();for(let t=0,n=e.length;t<n;t++)this.expandByPoint(e[t]);return this}setFromCenterAndSize(e,t){const n=rn.copy(t).multiplyScalar(.5);return this.min.copy(e).sub(n),this.max.copy(e).add(n),this}setFromObject(e,t=!1){return this.makeEmpty(),this.expandByObject(e,t)}clone(){return new this.constructor().copy(this)}copy(e){return this.min.copy(e.min),this.max.copy(e.max),this}makeEmpty(){return this.min.x=this.min.y=this.min.z=1/0,this.max.x=this.max.y=this.max.z=-1/0,this}isEmpty(){return this.max.x<this.min.x||this.max.y<this.min.y||this.max.z<this.min.z}getCenter(e){return this.isEmpty()?e.set(0,0,0):e.addVectors(this.min,this.max).multiplyScalar(.5)}getSize(e){return this.isEmpty()?e.set(0,0,0):e.subVectors(this.max,this.min)}expandByPoint(e){return this.min.min(e),this.max.max(e),this}expandByVector(e){return this.min.sub(e),this.max.add(e),this}expandByScalar(e){return this.min.addScalar(-e),this.max.addScalar(e),this}expandByObject(e,t=!1){e.updateWorldMatrix(!1,!1);const n=e.geometry;if(n!==void 0){const r=n.getAttribute("position");if(t===!0&&r!==void 0&&e.isInstancedMesh!==!0)for(let o=0,a=r.count;o<a;o++)e.isMesh===!0?e.getVertexPosition(o,rn):rn.fromBufferAttribute(r,o),rn.applyMatrix4(e.matrixWorld),this.expandByPoint(rn);else e.boundingBox!==void 0?(e.boundingBox===null&&e.computeBoundingBox(),Js.copy(e.boundingBox)):(n.boundingBox===null&&n.computeBoundingBox(),Js.copy(n.boundingBox)),Js.applyMatrix4(e.matrixWorld),this.union(Js)}const s=e.children;for(let r=0,o=s.length;r<o;r++)this.expandByObject(s[r],t);return this}containsPoint(e){return e.x>=this.min.x&&e.x<=this.max.x&&e.y>=this.min.y&&e.y<=this.max.y&&e.z>=this.min.z&&e.z<=this.max.z}containsBox(e){return this.min.x<=e.min.x&&e.max.x<=this.max.x&&this.min.y<=e.min.y&&e.max.y<=this.max.y&&this.min.z<=e.min.z&&e.max.z<=this.max.z}getParameter(e,t){return t.set((e.x-this.min.x)/(this.max.x-this.min.x),(e.y-this.min.y)/(this.max.y-this.min.y),(e.z-this.min.z)/(this.max.z-this.min.z))}intersectsBox(e){return e.max.x>=this.min.x&&e.min.x<=this.max.x&&e.max.y>=this.min.y&&e.min.y<=this.max.y&&e.max.z>=this.min.z&&e.min.z<=this.max.z}intersectsSphere(e){return this.clampPoint(e.center,rn),rn.distanceToSquared(e.center)<=e.radius*e.radius}intersectsPlane(e){let t,n;return e.normal.x>0?(t=e.normal.x*this.min.x,n=e.normal.x*this.max.x):(t=e.normal.x*this.max.x,n=e.normal.x*this.min.x),e.normal.y>0?(t+=e.normal.y*this.min.y,n+=e.normal.y*this.max.y):(t+=e.normal.y*this.max.y,n+=e.normal.y*this.min.y),e.normal.z>0?(t+=e.normal.z*this.min.z,n+=e.normal.z*this.max.z):(t+=e.normal.z*this.max.z,n+=e.normal.z*this.min.z),t<=-e.constant&&n>=-e.constant}intersectsTriangle(e){if(this.isEmpty())return!1;this.getCenter(ms),Qs.subVectors(this.max,ms),wi.subVectors(e.a,ms),Pi.subVectors(e.b,ms),Li.subVectors(e.c,ms),kn.subVectors(Pi,wi),zn.subVectors(Li,Pi),oi.subVectors(wi,Li);let t=[0,-kn.z,kn.y,0,-zn.z,zn.y,0,-oi.z,oi.y,kn.z,0,-kn.x,zn.z,0,-zn.x,oi.z,0,-oi.x,-kn.y,kn.x,0,-zn.y,zn.x,0,-oi.y,oi.x,0];return!Po(t,wi,Pi,Li,Qs)||(t=[1,0,0,0,1,0,0,0,1],!Po(t,wi,Pi,Li,Qs))?!1:(er.crossVectors(kn,zn),t=[er.x,er.y,er.z],Po(t,wi,Pi,Li,Qs))}clampPoint(e,t){return t.copy(e).clamp(this.min,this.max)}distanceToPoint(e){return this.clampPoint(e,rn).distanceTo(e)}getBoundingSphere(e){return this.isEmpty()?e.makeEmpty():(this.getCenter(e.center),e.radius=this.getSize(rn).length()*.5),e}intersect(e){return this.min.max(e.min),this.max.min(e.max),this.isEmpty()&&this.makeEmpty(),this}union(e){return this.min.min(e.min),this.max.max(e.max),this}applyMatrix4(e){return this.isEmpty()?this:(Tn[0].set(this.min.x,this.min.y,this.min.z).applyMatrix4(e),Tn[1].set(this.min.x,this.min.y,this.max.z).applyMatrix4(e),Tn[2].set(this.min.x,this.max.y,this.min.z).applyMatrix4(e),Tn[3].set(this.min.x,this.max.y,this.max.z).applyMatrix4(e),Tn[4].set(this.max.x,this.min.y,this.min.z).applyMatrix4(e),Tn[5].set(this.max.x,this.min.y,this.max.z).applyMatrix4(e),Tn[6].set(this.max.x,this.max.y,this.min.z).applyMatrix4(e),Tn[7].set(this.max.x,this.max.y,this.max.z).applyMatrix4(e),this.setFromPoints(Tn),this)}translate(e){return this.min.add(e),this.max.add(e),this}equals(e){return e.min.equals(this.min)&&e.max.equals(this.max)}toJSON(){return{min:this.min.toArray(),max:this.max.toArray()}}fromJSON(e){return this.min.fromArray(e.min),this.max.fromArray(e.max),this}}const Tn=[new B,new B,new B,new B,new B,new B,new B,new B],rn=new B,Js=new bn,wi=new B,Pi=new B,Li=new B,kn=new B,zn=new B,oi=new B,ms=new B,Qs=new B,er=new B,ai=new B;function Po(i,e,t,n,s){for(let r=0,o=i.length-3;r<=o;r+=3){ai.fromArray(i,r);const a=s.x*Math.abs(ai.x)+s.y*Math.abs(ai.y)+s.z*Math.abs(ai.z),c=e.dot(ai),l=t.dot(ai),d=n.dot(ai);if(Math.max(-Math.max(c,l,d),Math.min(c,l,d))>a)return!1}return!0}const eg=new bn,gs=new B,Lo=new B;class On{constructor(e=new B,t=-1){this.isSphere=!0,this.center=e,this.radius=t}set(e,t){return this.center.copy(e),this.radius=t,this}setFromPoints(e,t){const n=this.center;t!==void 0?n.copy(t):eg.setFromPoints(e).getCenter(n);let s=0;for(let r=0,o=e.length;r<o;r++)s=Math.max(s,n.distanceToSquared(e[r]));return this.radius=Math.sqrt(s),this}copy(e){return this.center.copy(e.center),this.radius=e.radius,this}isEmpty(){return this.radius<0}makeEmpty(){return this.center.set(0,0,0),this.radius=-1,this}containsPoint(e){return e.distanceToSquared(this.center)<=this.radius*this.radius}distanceToPoint(e){return e.distanceTo(this.center)-this.radius}intersectsSphere(e){const t=this.radius+e.radius;return e.center.distanceToSquared(this.center)<=t*t}intersectsBox(e){return e.intersectsSphere(this)}intersectsPlane(e){return Math.abs(e.distanceToPoint(this.center))<=this.radius}clampPoint(e,t){const n=this.center.distanceToSquared(e);return t.copy(e),n>this.radius*this.radius&&(t.sub(this.center).normalize(),t.multiplyScalar(this.radius).add(this.center)),t}getBoundingBox(e){return this.isEmpty()?(e.makeEmpty(),e):(e.set(this.center,this.center),e.expandByScalar(this.radius),e)}applyMatrix4(e){return this.center.applyMatrix4(e),this.radius=this.radius*e.getMaxScaleOnAxis(),this}translate(e){return this.center.add(e),this}expandByPoint(e){if(this.isEmpty())return this.center.copy(e),this.radius=0,this;gs.subVectors(e,this.center);const t=gs.lengthSq();if(t>this.radius*this.radius){const n=Math.sqrt(t),s=(n-this.radius)*.5;this.center.addScaledVector(gs,s/n),this.radius+=s}return this}union(e){return e.isEmpty()?this:this.isEmpty()?(this.copy(e),this):(this.center.equals(e.center)===!0?this.radius=Math.max(this.radius,e.radius):(Lo.subVectors(e.center,this.center).setLength(e.radius),this.expandByPoint(gs.copy(e.center).add(Lo)),this.expandByPoint(gs.copy(e.center).sub(Lo))),this)}equals(e){return e.center.equals(this.center)&&e.radius===this.radius}clone(){return new this.constructor().copy(this)}toJSON(){return{radius:this.radius,center:this.center.toArray()}}fromJSON(e){return this.radius=e.radius,this.center.fromArray(e.center),this}}const An=new B,Io=new B,tr=new B,Hn=new B,Do=new B,nr=new B,No=new B;class ro{constructor(e=new B,t=new B(0,0,-1)){this.origin=e,this.direction=t}set(e,t){return this.origin.copy(e),this.direction.copy(t),this}copy(e){return this.origin.copy(e.origin),this.direction.copy(e.direction),this}at(e,t){return t.copy(this.origin).addScaledVector(this.direction,e)}lookAt(e){return this.direction.copy(e).sub(this.origin).normalize(),this}recast(e){return this.origin.copy(this.at(e,An)),this}closestPointToPoint(e,t){t.subVectors(e,this.origin);const n=t.dot(this.direction);return n<0?t.copy(this.origin):t.copy(this.origin).addScaledVector(this.direction,n)}distanceToPoint(e){return Math.sqrt(this.distanceSqToPoint(e))}distanceSqToPoint(e){const t=An.subVectors(e,this.origin).dot(this.direction);return t<0?this.origin.distanceToSquared(e):(An.copy(this.origin).addScaledVector(this.direction,t),An.distanceToSquared(e))}distanceSqToSegment(e,t,n,s){Io.copy(e).add(t).multiplyScalar(.5),tr.copy(t).sub(e).normalize(),Hn.copy(this.origin).sub(Io);const r=e.distanceTo(t)*.5,o=-this.direction.dot(tr),a=Hn.dot(this.direction),c=-Hn.dot(tr),l=Hn.lengthSq(),d=Math.abs(1-o*o);let u,h,f,g;if(d>0)if(u=o*c-a,h=o*a-c,g=r*d,u>=0)if(h>=-g)if(h<=g){const _=1/d;u*=_,h*=_,f=u*(u+o*h+2*a)+h*(o*u+h+2*c)+l}else h=r,u=Math.max(0,-(o*h+a)),f=-u*u+h*(h+2*c)+l;else h=-r,u=Math.max(0,-(o*h+a)),f=-u*u+h*(h+2*c)+l;else h<=-g?(u=Math.max(0,-(-o*r+a)),h=u>0?-r:Math.min(Math.max(-r,-c),r),f=-u*u+h*(h+2*c)+l):h<=g?(u=0,h=Math.min(Math.max(-r,-c),r),f=h*(h+2*c)+l):(u=Math.max(0,-(o*r+a)),h=u>0?r:Math.min(Math.max(-r,-c),r),f=-u*u+h*(h+2*c)+l);else h=o>0?-r:r,u=Math.max(0,-(o*h+a)),f=-u*u+h*(h+2*c)+l;return n&&n.copy(this.origin).addScaledVector(this.direction,u),s&&s.copy(Io).addScaledVector(tr,h),f}intersectSphere(e,t){An.subVectors(e.center,this.origin);const n=An.dot(this.direction),s=An.dot(An)-n*n,r=e.radius*e.radius;if(s>r)return null;const o=Math.sqrt(r-s),a=n-o,c=n+o;return c<0?null:a<0?this.at(c,t):this.at(a,t)}intersectsSphere(e){return e.radius<0?!1:this.distanceSqToPoint(e.center)<=e.radius*e.radius}distanceToPlane(e){const t=e.normal.dot(this.direction);if(t===0)return e.distanceToPoint(this.origin)===0?0:null;const n=-(this.origin.dot(e.normal)+e.constant)/t;return n>=0?n:null}intersectPlane(e,t){const n=this.distanceToPlane(e);return n===null?null:this.at(n,t)}intersectsPlane(e){const t=e.distanceToPoint(this.origin);return t===0||e.normal.dot(this.direction)*t<0}intersectBox(e,t){let n,s,r,o,a,c;const l=1/this.direction.x,d=1/this.direction.y,u=1/this.direction.z,h=this.origin;return l>=0?(n=(e.min.x-h.x)*l,s=(e.max.x-h.x)*l):(n=(e.max.x-h.x)*l,s=(e.min.x-h.x)*l),d>=0?(r=(e.min.y-h.y)*d,o=(e.max.y-h.y)*d):(r=(e.max.y-h.y)*d,o=(e.min.y-h.y)*d),n>o||r>s||((r>n||isNaN(n))&&(n=r),(o<s||isNaN(s))&&(s=o),u>=0?(a=(e.min.z-h.z)*u,c=(e.max.z-h.z)*u):(a=(e.max.z-h.z)*u,c=(e.min.z-h.z)*u),n>c||a>s)||((a>n||n!==n)&&(n=a),(c<s||s!==s)&&(s=c),s<0)?null:this.at(n>=0?n:s,t)}intersectsBox(e){return this.intersectBox(e,An)!==null}intersectTriangle(e,t,n,s,r){Do.subVectors(t,e),nr.subVectors(n,e),No.crossVectors(Do,nr);let o=this.direction.dot(No),a;if(o>0){if(s)return null;a=1}else if(o<0)a=-1,o=-o;else return null;Hn.subVectors(this.origin,e);const c=a*this.direction.dot(nr.crossVectors(Hn,nr));if(c<0)return null;const l=a*this.direction.dot(Do.cross(Hn));if(l<0||c+l>o)return null;const d=-a*Hn.dot(No);return d<0?null:this.at(d/o,r)}applyMatrix4(e){return this.origin.applyMatrix4(e),this.direction.transformDirection(e),this}equals(e){return e.origin.equals(this.origin)&&e.direction.equals(this.direction)}clone(){return new this.constructor().copy(this)}}class nt{constructor(e,t,n,s,r,o,a,c,l,d,u,h,f,g,_,m){nt.prototype.isMatrix4=!0,this.elements=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1],e!==void 0&&this.set(e,t,n,s,r,o,a,c,l,d,u,h,f,g,_,m)}set(e,t,n,s,r,o,a,c,l,d,u,h,f,g,_,m){const p=this.elements;return p[0]=e,p[4]=t,p[8]=n,p[12]=s,p[1]=r,p[5]=o,p[9]=a,p[13]=c,p[2]=l,p[6]=d,p[10]=u,p[14]=h,p[3]=f,p[7]=g,p[11]=_,p[15]=m,this}identity(){return this.set(1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1),this}clone(){return new nt().fromArray(this.elements)}copy(e){const t=this.elements,n=e.elements;return t[0]=n[0],t[1]=n[1],t[2]=n[2],t[3]=n[3],t[4]=n[4],t[5]=n[5],t[6]=n[6],t[7]=n[7],t[8]=n[8],t[9]=n[9],t[10]=n[10],t[11]=n[11],t[12]=n[12],t[13]=n[13],t[14]=n[14],t[15]=n[15],this}copyPosition(e){const t=this.elements,n=e.elements;return t[12]=n[12],t[13]=n[13],t[14]=n[14],this}setFromMatrix3(e){const t=e.elements;return this.set(t[0],t[3],t[6],0,t[1],t[4],t[7],0,t[2],t[5],t[8],0,0,0,0,1),this}extractBasis(e,t,n){return e.setFromMatrixColumn(this,0),t.setFromMatrixColumn(this,1),n.setFromMatrixColumn(this,2),this}makeBasis(e,t,n){return this.set(e.x,t.x,n.x,0,e.y,t.y,n.y,0,e.z,t.z,n.z,0,0,0,0,1),this}extractRotation(e){const t=this.elements,n=e.elements,s=1/Ii.setFromMatrixColumn(e,0).length(),r=1/Ii.setFromMatrixColumn(e,1).length(),o=1/Ii.setFromMatrixColumn(e,2).length();return t[0]=n[0]*s,t[1]=n[1]*s,t[2]=n[2]*s,t[3]=0,t[4]=n[4]*r,t[5]=n[5]*r,t[6]=n[6]*r,t[7]=0,t[8]=n[8]*o,t[9]=n[9]*o,t[10]=n[10]*o,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromEuler(e){const t=this.elements,n=e.x,s=e.y,r=e.z,o=Math.cos(n),a=Math.sin(n),c=Math.cos(s),l=Math.sin(s),d=Math.cos(r),u=Math.sin(r);if(e.order==="XYZ"){const h=o*d,f=o*u,g=a*d,_=a*u;t[0]=c*d,t[4]=-c*u,t[8]=l,t[1]=f+g*l,t[5]=h-_*l,t[9]=-a*c,t[2]=_-h*l,t[6]=g+f*l,t[10]=o*c}else if(e.order==="YXZ"){const h=c*d,f=c*u,g=l*d,_=l*u;t[0]=h+_*a,t[4]=g*a-f,t[8]=o*l,t[1]=o*u,t[5]=o*d,t[9]=-a,t[2]=f*a-g,t[6]=_+h*a,t[10]=o*c}else if(e.order==="ZXY"){const h=c*d,f=c*u,g=l*d,_=l*u;t[0]=h-_*a,t[4]=-o*u,t[8]=g+f*a,t[1]=f+g*a,t[5]=o*d,t[9]=_-h*a,t[2]=-o*l,t[6]=a,t[10]=o*c}else if(e.order==="ZYX"){const h=o*d,f=o*u,g=a*d,_=a*u;t[0]=c*d,t[4]=g*l-f,t[8]=h*l+_,t[1]=c*u,t[5]=_*l+h,t[9]=f*l-g,t[2]=-l,t[6]=a*c,t[10]=o*c}else if(e.order==="YZX"){const h=o*c,f=o*l,g=a*c,_=a*l;t[0]=c*d,t[4]=_-h*u,t[8]=g*u+f,t[1]=u,t[5]=o*d,t[9]=-a*d,t[2]=-l*d,t[6]=f*u+g,t[10]=h-_*u}else if(e.order==="XZY"){const h=o*c,f=o*l,g=a*c,_=a*l;t[0]=c*d,t[4]=-u,t[8]=l*d,t[1]=h*u+_,t[5]=o*d,t[9]=f*u-g,t[2]=g*u-f,t[6]=a*d,t[10]=_*u+h}return t[3]=0,t[7]=0,t[11]=0,t[12]=0,t[13]=0,t[14]=0,t[15]=1,this}makeRotationFromQuaternion(e){return this.compose(tg,e,ng)}lookAt(e,t,n){const s=this.elements;return qt.subVectors(e,t),qt.lengthSq()===0&&(qt.z=1),qt.normalize(),Gn.crossVectors(n,qt),Gn.lengthSq()===0&&(Math.abs(n.z)===1?qt.x+=1e-4:qt.z+=1e-4,qt.normalize(),Gn.crossVectors(n,qt)),Gn.normalize(),ir.crossVectors(qt,Gn),s[0]=Gn.x,s[4]=ir.x,s[8]=qt.x,s[1]=Gn.y,s[5]=ir.y,s[9]=qt.y,s[2]=Gn.z,s[6]=ir.z,s[10]=qt.z,this}multiply(e){return this.multiplyMatrices(this,e)}premultiply(e){return this.multiplyMatrices(e,this)}multiplyMatrices(e,t){const n=e.elements,s=t.elements,r=this.elements,o=n[0],a=n[4],c=n[8],l=n[12],d=n[1],u=n[5],h=n[9],f=n[13],g=n[2],_=n[6],m=n[10],p=n[14],E=n[3],S=n[7],y=n[11],A=n[15],T=s[0],C=s[4],I=s[8],x=s[12],v=s[1],b=s[5],P=s[9],N=s[13],k=s[2],K=s[6],Q=s[10],J=s[14],z=s[3],F=s[7],w=s[11],V=s[15];return r[0]=o*T+a*v+c*k+l*z,r[4]=o*C+a*b+c*K+l*F,r[8]=o*I+a*P+c*Q+l*w,r[12]=o*x+a*N+c*J+l*V,r[1]=d*T+u*v+h*k+f*z,r[5]=d*C+u*b+h*K+f*F,r[9]=d*I+u*P+h*Q+f*w,r[13]=d*x+u*N+h*J+f*V,r[2]=g*T+_*v+m*k+p*z,r[6]=g*C+_*b+m*K+p*F,r[10]=g*I+_*P+m*Q+p*w,r[14]=g*x+_*N+m*J+p*V,r[3]=E*T+S*v+y*k+A*z,r[7]=E*C+S*b+y*K+A*F,r[11]=E*I+S*P+y*Q+A*w,r[15]=E*x+S*N+y*J+A*V,this}multiplyScalar(e){const t=this.elements;return t[0]*=e,t[4]*=e,t[8]*=e,t[12]*=e,t[1]*=e,t[5]*=e,t[9]*=e,t[13]*=e,t[2]*=e,t[6]*=e,t[10]*=e,t[14]*=e,t[3]*=e,t[7]*=e,t[11]*=e,t[15]*=e,this}determinant(){const e=this.elements,t=e[0],n=e[4],s=e[8],r=e[12],o=e[1],a=e[5],c=e[9],l=e[13],d=e[2],u=e[6],h=e[10],f=e[14],g=e[3],_=e[7],m=e[11],p=e[15];return g*(+r*c*u-s*l*u-r*a*h+n*l*h+s*a*f-n*c*f)+_*(+t*c*f-t*l*h+r*o*h-s*o*f+s*l*d-r*c*d)+m*(+t*l*u-t*a*f-r*o*u+n*o*f+r*a*d-n*l*d)+p*(-s*a*d-t*c*u+t*a*h+s*o*u-n*o*h+n*c*d)}transpose(){const e=this.elements;let t;return t=e[1],e[1]=e[4],e[4]=t,t=e[2],e[2]=e[8],e[8]=t,t=e[6],e[6]=e[9],e[9]=t,t=e[3],e[3]=e[12],e[12]=t,t=e[7],e[7]=e[13],e[13]=t,t=e[11],e[11]=e[14],e[14]=t,this}setPosition(e,t,n){const s=this.elements;return e.isVector3?(s[12]=e.x,s[13]=e.y,s[14]=e.z):(s[12]=e,s[13]=t,s[14]=n),this}invert(){const e=this.elements,t=e[0],n=e[1],s=e[2],r=e[3],o=e[4],a=e[5],c=e[6],l=e[7],d=e[8],u=e[9],h=e[10],f=e[11],g=e[12],_=e[13],m=e[14],p=e[15],E=u*m*l-_*h*l+_*c*f-a*m*f-u*c*p+a*h*p,S=g*h*l-d*m*l-g*c*f+o*m*f+d*c*p-o*h*p,y=d*_*l-g*u*l+g*a*f-o*_*f-d*a*p+o*u*p,A=g*u*c-d*_*c-g*a*h+o*_*h+d*a*m-o*u*m,T=t*E+n*S+s*y+r*A;if(T===0)return this.set(0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0);const C=1/T;return e[0]=E*C,e[1]=(_*h*r-u*m*r-_*s*f+n*m*f+u*s*p-n*h*p)*C,e[2]=(a*m*r-_*c*r+_*s*l-n*m*l-a*s*p+n*c*p)*C,e[3]=(u*c*r-a*h*r-u*s*l+n*h*l+a*s*f-n*c*f)*C,e[4]=S*C,e[5]=(d*m*r-g*h*r+g*s*f-t*m*f-d*s*p+t*h*p)*C,e[6]=(g*c*r-o*m*r-g*s*l+t*m*l+o*s*p-t*c*p)*C,e[7]=(o*h*r-d*c*r+d*s*l-t*h*l-o*s*f+t*c*f)*C,e[8]=y*C,e[9]=(g*u*r-d*_*r-g*n*f+t*_*f+d*n*p-t*u*p)*C,e[10]=(o*_*r-g*a*r+g*n*l-t*_*l-o*n*p+t*a*p)*C,e[11]=(d*a*r-o*u*r-d*n*l+t*u*l+o*n*f-t*a*f)*C,e[12]=A*C,e[13]=(d*_*s-g*u*s+g*n*h-t*_*h-d*n*m+t*u*m)*C,e[14]=(g*a*s-o*_*s-g*n*c+t*_*c+o*n*m-t*a*m)*C,e[15]=(o*u*s-d*a*s+d*n*c-t*u*c-o*n*h+t*a*h)*C,this}scale(e){const t=this.elements,n=e.x,s=e.y,r=e.z;return t[0]*=n,t[4]*=s,t[8]*=r,t[1]*=n,t[5]*=s,t[9]*=r,t[2]*=n,t[6]*=s,t[10]*=r,t[3]*=n,t[7]*=s,t[11]*=r,this}getMaxScaleOnAxis(){const e=this.elements,t=e[0]*e[0]+e[1]*e[1]+e[2]*e[2],n=e[4]*e[4]+e[5]*e[5]+e[6]*e[6],s=e[8]*e[8]+e[9]*e[9]+e[10]*e[10];return Math.sqrt(Math.max(t,n,s))}makeTranslation(e,t,n){return e.isVector3?this.set(1,0,0,e.x,0,1,0,e.y,0,0,1,e.z,0,0,0,1):this.set(1,0,0,e,0,1,0,t,0,0,1,n,0,0,0,1),this}makeRotationX(e){const t=Math.cos(e),n=Math.sin(e);return this.set(1,0,0,0,0,t,-n,0,0,n,t,0,0,0,0,1),this}makeRotationY(e){const t=Math.cos(e),n=Math.sin(e);return this.set(t,0,n,0,0,1,0,0,-n,0,t,0,0,0,0,1),this}makeRotationZ(e){const t=Math.cos(e),n=Math.sin(e);return this.set(t,-n,0,0,n,t,0,0,0,0,1,0,0,0,0,1),this}makeRotationAxis(e,t){const n=Math.cos(t),s=Math.sin(t),r=1-n,o=e.x,a=e.y,c=e.z,l=r*o,d=r*a;return this.set(l*o+n,l*a-s*c,l*c+s*a,0,l*a+s*c,d*a+n,d*c-s*o,0,l*c-s*a,d*c+s*o,r*c*c+n,0,0,0,0,1),this}makeScale(e,t,n){return this.set(e,0,0,0,0,t,0,0,0,0,n,0,0,0,0,1),this}makeShear(e,t,n,s,r,o){return this.set(1,n,r,0,e,1,o,0,t,s,1,0,0,0,0,1),this}compose(e,t,n){const s=this.elements,r=t._x,o=t._y,a=t._z,c=t._w,l=r+r,d=o+o,u=a+a,h=r*l,f=r*d,g=r*u,_=o*d,m=o*u,p=a*u,E=c*l,S=c*d,y=c*u,A=n.x,T=n.y,C=n.z;return s[0]=(1-(_+p))*A,s[1]=(f+y)*A,s[2]=(g-S)*A,s[3]=0,s[4]=(f-y)*T,s[5]=(1-(h+p))*T,s[6]=(m+E)*T,s[7]=0,s[8]=(g+S)*C,s[9]=(m-E)*C,s[10]=(1-(h+_))*C,s[11]=0,s[12]=e.x,s[13]=e.y,s[14]=e.z,s[15]=1,this}decompose(e,t,n){const s=this.elements;let r=Ii.set(s[0],s[1],s[2]).length();const o=Ii.set(s[4],s[5],s[6]).length(),a=Ii.set(s[8],s[9],s[10]).length();this.determinant()<0&&(r=-r),e.x=s[12],e.y=s[13],e.z=s[14],on.copy(this);const l=1/r,d=1/o,u=1/a;return on.elements[0]*=l,on.elements[1]*=l,on.elements[2]*=l,on.elements[4]*=d,on.elements[5]*=d,on.elements[6]*=d,on.elements[8]*=u,on.elements[9]*=u,on.elements[10]*=u,t.setFromRotationMatrix(on),n.x=r,n.y=o,n.z=a,this}makePerspective(e,t,n,s,r,o,a=Dn){const c=this.elements,l=2*r/(t-e),d=2*r/(n-s),u=(t+e)/(t-e),h=(n+s)/(n-s);let f,g;if(a===Dn)f=-(o+r)/(o-r),g=-2*o*r/(o-r);else if(a===$r)f=-o/(o-r),g=-o*r/(o-r);else throw new Error("THREE.Matrix4.makePerspective(): Invalid coordinate system: "+a);return c[0]=l,c[4]=0,c[8]=u,c[12]=0,c[1]=0,c[5]=d,c[9]=h,c[13]=0,c[2]=0,c[6]=0,c[10]=f,c[14]=g,c[3]=0,c[7]=0,c[11]=-1,c[15]=0,this}makeOrthographic(e,t,n,s,r,o,a=Dn){const c=this.elements,l=1/(t-e),d=1/(n-s),u=1/(o-r),h=(t+e)*l,f=(n+s)*d;let g,_;if(a===Dn)g=(o+r)*u,_=-2*u;else if(a===$r)g=r*u,_=-1*u;else throw new Error("THREE.Matrix4.makeOrthographic(): Invalid coordinate system: "+a);return c[0]=2*l,c[4]=0,c[8]=0,c[12]=-h,c[1]=0,c[5]=2*d,c[9]=0,c[13]=-f,c[2]=0,c[6]=0,c[10]=_,c[14]=-g,c[3]=0,c[7]=0,c[11]=0,c[15]=1,this}equals(e){const t=this.elements,n=e.elements;for(let s=0;s<16;s++)if(t[s]!==n[s])return!1;return!0}fromArray(e,t=0){for(let n=0;n<16;n++)this.elements[n]=e[n+t];return this}toArray(e=[],t=0){const n=this.elements;return e[t]=n[0],e[t+1]=n[1],e[t+2]=n[2],e[t+3]=n[3],e[t+4]=n[4],e[t+5]=n[5],e[t+6]=n[6],e[t+7]=n[7],e[t+8]=n[8],e[t+9]=n[9],e[t+10]=n[10],e[t+11]=n[11],e[t+12]=n[12],e[t+13]=n[13],e[t+14]=n[14],e[t+15]=n[15],e}}const Ii=new B,on=new nt,tg=new B(0,0,0),ng=new B(1,1,1),Gn=new B,ir=new B,qt=new B,Pl=new nt,Ll=new ni;class Sn{constructor(e=0,t=0,n=0,s=Sn.DEFAULT_ORDER){this.isEuler=!0,this._x=e,this._y=t,this._z=n,this._order=s}get x(){return this._x}set x(e){this._x=e,this._onChangeCallback()}get y(){return this._y}set y(e){this._y=e,this._onChangeCallback()}get z(){return this._z}set z(e){this._z=e,this._onChangeCallback()}get order(){return this._order}set order(e){this._order=e,this._onChangeCallback()}set(e,t,n,s=this._order){return this._x=e,this._y=t,this._z=n,this._order=s,this._onChangeCallback(),this}clone(){return new this.constructor(this._x,this._y,this._z,this._order)}copy(e){return this._x=e._x,this._y=e._y,this._z=e._z,this._order=e._order,this._onChangeCallback(),this}setFromRotationMatrix(e,t=this._order,n=!0){const s=e.elements,r=s[0],o=s[4],a=s[8],c=s[1],l=s[5],d=s[9],u=s[2],h=s[6],f=s[10];switch(t){case"XYZ":this._y=Math.asin(Ze(a,-1,1)),Math.abs(a)<.9999999?(this._x=Math.atan2(-d,f),this._z=Math.atan2(-o,r)):(this._x=Math.atan2(h,l),this._z=0);break;case"YXZ":this._x=Math.asin(-Ze(d,-1,1)),Math.abs(d)<.9999999?(this._y=Math.atan2(a,f),this._z=Math.atan2(c,l)):(this._y=Math.atan2(-u,r),this._z=0);break;case"ZXY":this._x=Math.asin(Ze(h,-1,1)),Math.abs(h)<.9999999?(this._y=Math.atan2(-u,f),this._z=Math.atan2(-o,l)):(this._y=0,this._z=Math.atan2(c,r));break;case"ZYX":this._y=Math.asin(-Ze(u,-1,1)),Math.abs(u)<.9999999?(this._x=Math.atan2(h,f),this._z=Math.atan2(c,r)):(this._x=0,this._z=Math.atan2(-o,l));break;case"YZX":this._z=Math.asin(Ze(c,-1,1)),Math.abs(c)<.9999999?(this._x=Math.atan2(-d,l),this._y=Math.atan2(-u,r)):(this._x=0,this._y=Math.atan2(a,f));break;case"XZY":this._z=Math.asin(-Ze(o,-1,1)),Math.abs(o)<.9999999?(this._x=Math.atan2(h,l),this._y=Math.atan2(a,r)):(this._x=Math.atan2(-d,f),this._y=0);break;default:console.warn("THREE.Euler: .setFromRotationMatrix() encountered an unknown order: "+t)}return this._order=t,n===!0&&this._onChangeCallback(),this}setFromQuaternion(e,t,n){return Pl.makeRotationFromQuaternion(e),this.setFromRotationMatrix(Pl,t,n)}setFromVector3(e,t=this._order){return this.set(e.x,e.y,e.z,t)}reorder(e){return Ll.setFromEuler(this),this.setFromQuaternion(Ll,e)}equals(e){return e._x===this._x&&e._y===this._y&&e._z===this._z&&e._order===this._order}fromArray(e){return this._x=e[0],this._y=e[1],this._z=e[2],e[3]!==void 0&&(this._order=e[3]),this._onChangeCallback(),this}toArray(e=[],t=0){return e[t]=this._x,e[t+1]=this._y,e[t+2]=this._z,e[t+3]=this._order,e}_onChange(e){return this._onChangeCallback=e,this}_onChangeCallback(){}*[Symbol.iterator](){yield this._x,yield this._y,yield this._z,yield this._order}}Sn.DEFAULT_ORDER="XYZ";class Fc{constructor(){this.mask=1}set(e){this.mask=(1<<e|0)>>>0}enable(e){this.mask|=1<<e|0}enableAll(){this.mask=-1}toggle(e){this.mask^=1<<e|0}disable(e){this.mask&=~(1<<e|0)}disableAll(){this.mask=0}test(e){return(this.mask&e.mask)!==0}isEnabled(e){return(this.mask&(1<<e|0))!==0}}let ig=0;const Il=new B,Di=new ni,Cn=new nt,sr=new B,_s=new B,sg=new B,rg=new ni,Dl=new B(1,0,0),Nl=new B(0,1,0),Ul=new B(0,0,1),Fl={type:"added"},og={type:"removed"},Ni={type:"childadded",child:null},Uo={type:"childremoved",child:null};class yt extends us{constructor(){super(),this.isObject3D=!0,Object.defineProperty(this,"id",{value:ig++}),this.uuid=Un(),this.name="",this.type="Object3D",this.parent=null,this.children=[],this.up=yt.DEFAULT_UP.clone();const e=new B,t=new Sn,n=new ni,s=new B(1,1,1);function r(){n.setFromEuler(t,!1)}function o(){t.setFromQuaternion(n,void 0,!1)}t._onChange(r),n._onChange(o),Object.defineProperties(this,{position:{configurable:!0,enumerable:!0,value:e},rotation:{configurable:!0,enumerable:!0,value:t},quaternion:{configurable:!0,enumerable:!0,value:n},scale:{configurable:!0,enumerable:!0,value:s},modelViewMatrix:{value:new nt},normalMatrix:{value:new Ve}}),this.matrix=new nt,this.matrixWorld=new nt,this.matrixAutoUpdate=yt.DEFAULT_MATRIX_AUTO_UPDATE,this.matrixWorldAutoUpdate=yt.DEFAULT_MATRIX_WORLD_AUTO_UPDATE,this.matrixWorldNeedsUpdate=!1,this.layers=new Fc,this.visible=!0,this.castShadow=!1,this.receiveShadow=!1,this.frustumCulled=!0,this.renderOrder=0,this.animations=[],this.customDepthMaterial=void 0,this.customDistanceMaterial=void 0,this.userData={}}onBeforeShadow(){}onAfterShadow(){}onBeforeRender(){}onAfterRender(){}applyMatrix4(e){this.matrixAutoUpdate&&this.updateMatrix(),this.matrix.premultiply(e),this.matrix.decompose(this.position,this.quaternion,this.scale)}applyQuaternion(e){return this.quaternion.premultiply(e),this}setRotationFromAxisAngle(e,t){this.quaternion.setFromAxisAngle(e,t)}setRotationFromEuler(e){this.quaternion.setFromEuler(e,!0)}setRotationFromMatrix(e){this.quaternion.setFromRotationMatrix(e)}setRotationFromQuaternion(e){this.quaternion.copy(e)}rotateOnAxis(e,t){return Di.setFromAxisAngle(e,t),this.quaternion.multiply(Di),this}rotateOnWorldAxis(e,t){return Di.setFromAxisAngle(e,t),this.quaternion.premultiply(Di),this}rotateX(e){return this.rotateOnAxis(Dl,e)}rotateY(e){return this.rotateOnAxis(Nl,e)}rotateZ(e){return this.rotateOnAxis(Ul,e)}translateOnAxis(e,t){return Il.copy(e).applyQuaternion(this.quaternion),this.position.add(Il.multiplyScalar(t)),this}translateX(e){return this.translateOnAxis(Dl,e)}translateY(e){return this.translateOnAxis(Nl,e)}translateZ(e){return this.translateOnAxis(Ul,e)}localToWorld(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4(this.matrixWorld)}worldToLocal(e){return this.updateWorldMatrix(!0,!1),e.applyMatrix4(Cn.copy(this.matrixWorld).invert())}lookAt(e,t,n){e.isVector3?sr.copy(e):sr.set(e,t,n);const s=this.parent;this.updateWorldMatrix(!0,!1),_s.setFromMatrixPosition(this.matrixWorld),this.isCamera||this.isLight?Cn.lookAt(_s,sr,this.up):Cn.lookAt(sr,_s,this.up),this.quaternion.setFromRotationMatrix(Cn),s&&(Cn.extractRotation(s.matrixWorld),Di.setFromRotationMatrix(Cn),this.quaternion.premultiply(Di.invert()))}add(e){if(arguments.length>1){for(let t=0;t<arguments.length;t++)this.add(arguments[t]);return this}return e===this?(console.error("THREE.Object3D.add: object can't be added as a child of itself.",e),this):(e&&e.isObject3D?(e.removeFromParent(),e.parent=this,this.children.push(e),e.dispatchEvent(Fl),Ni.child=e,this.dispatchEvent(Ni),Ni.child=null):console.error("THREE.Object3D.add: object not an instance of THREE.Object3D.",e),this)}remove(e){if(arguments.length>1){for(let n=0;n<arguments.length;n++)this.remove(arguments[n]);return this}const t=this.children.indexOf(e);return t!==-1&&(e.parent=null,this.children.splice(t,1),e.dispatchEvent(og),Uo.child=e,this.dispatchEvent(Uo),Uo.child=null),this}removeFromParent(){const e=this.parent;return e!==null&&e.remove(this),this}clear(){return this.remove(...this.children)}attach(e){return this.updateWorldMatrix(!0,!1),Cn.copy(this.matrixWorld).invert(),e.parent!==null&&(e.parent.updateWorldMatrix(!0,!1),Cn.multiply(e.parent.matrixWorld)),e.applyMatrix4(Cn),e.removeFromParent(),e.parent=this,this.children.push(e),e.updateWorldMatrix(!1,!0),e.dispatchEvent(Fl),Ni.child=e,this.dispatchEvent(Ni),Ni.child=null,this}getObjectById(e){return this.getObjectByProperty("id",e)}getObjectByName(e){return this.getObjectByProperty("name",e)}getObjectByProperty(e,t){if(this[e]===t)return this;for(let n=0,s=this.children.length;n<s;n++){const o=this.children[n].getObjectByProperty(e,t);if(o!==void 0)return o}}getObjectsByProperty(e,t,n=[]){this[e]===t&&n.push(this);const s=this.children;for(let r=0,o=s.length;r<o;r++)s[r].getObjectsByProperty(e,t,n);return n}getWorldPosition(e){return this.updateWorldMatrix(!0,!1),e.setFromMatrixPosition(this.matrixWorld)}getWorldQuaternion(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(_s,e,sg),e}getWorldScale(e){return this.updateWorldMatrix(!0,!1),this.matrixWorld.decompose(_s,rg,e),e}getWorldDirection(e){this.updateWorldMatrix(!0,!1);const t=this.matrixWorld.elements;return e.set(t[8],t[9],t[10]).normalize()}raycast(){}traverse(e){e(this);const t=this.children;for(let n=0,s=t.length;n<s;n++)t[n].traverse(e)}traverseVisible(e){if(this.visible===!1)return;e(this);const t=this.children;for(let n=0,s=t.length;n<s;n++)t[n].traverseVisible(e)}traverseAncestors(e){const t=this.parent;t!==null&&(e(t),t.traverseAncestors(e))}updateMatrix(){this.matrix.compose(this.position,this.quaternion,this.scale),this.matrixWorldNeedsUpdate=!0}updateMatrixWorld(e){this.matrixAutoUpdate&&this.updateMatrix(),(this.matrixWorldNeedsUpdate||e)&&(this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),this.matrixWorldNeedsUpdate=!1,e=!0);const t=this.children;for(let n=0,s=t.length;n<s;n++)t[n].updateMatrixWorld(e)}updateWorldMatrix(e,t){const n=this.parent;if(e===!0&&n!==null&&n.updateWorldMatrix(!0,!1),this.matrixAutoUpdate&&this.updateMatrix(),this.matrixWorldAutoUpdate===!0&&(this.parent===null?this.matrixWorld.copy(this.matrix):this.matrixWorld.multiplyMatrices(this.parent.matrixWorld,this.matrix)),t===!0){const s=this.children;for(let r=0,o=s.length;r<o;r++)s[r].updateWorldMatrix(!1,!0)}}toJSON(e){const t=e===void 0||typeof e=="string",n={};t&&(e={geometries:{},materials:{},textures:{},images:{},shapes:{},skeletons:{},animations:{},nodes:{}},n.metadata={version:4.7,type:"Object",generator:"Object3D.toJSON"});const s={};s.uuid=this.uuid,s.type=this.type,this.name!==""&&(s.name=this.name),this.castShadow===!0&&(s.castShadow=!0),this.receiveShadow===!0&&(s.receiveShadow=!0),this.visible===!1&&(s.visible=!1),this.frustumCulled===!1&&(s.frustumCulled=!1),this.renderOrder!==0&&(s.renderOrder=this.renderOrder),Object.keys(this.userData).length>0&&(s.userData=this.userData),s.layers=this.layers.mask,s.matrix=this.matrix.toArray(),s.up=this.up.toArray(),this.matrixAutoUpdate===!1&&(s.matrixAutoUpdate=!1),this.isInstancedMesh&&(s.type="InstancedMesh",s.count=this.count,s.instanceMatrix=this.instanceMatrix.toJSON(),this.instanceColor!==null&&(s.instanceColor=this.instanceColor.toJSON())),this.isBatchedMesh&&(s.type="BatchedMesh",s.perObjectFrustumCulled=this.perObjectFrustumCulled,s.sortObjects=this.sortObjects,s.drawRanges=this._drawRanges,s.reservedRanges=this._reservedRanges,s.geometryInfo=this._geometryInfo.map(a=>({...a,boundingBox:a.boundingBox?a.boundingBox.toJSON():void 0,boundingSphere:a.boundingSphere?a.boundingSphere.toJSON():void 0})),s.instanceInfo=this._instanceInfo.map(a=>({...a})),s.availableInstanceIds=this._availableInstanceIds.slice(),s.availableGeometryIds=this._availableGeometryIds.slice(),s.nextIndexStart=this._nextIndexStart,s.nextVertexStart=this._nextVertexStart,s.geometryCount=this._geometryCount,s.maxInstanceCount=this._maxInstanceCount,s.maxVertexCount=this._maxVertexCount,s.maxIndexCount=this._maxIndexCount,s.geometryInitialized=this._geometryInitialized,s.matricesTexture=this._matricesTexture.toJSON(e),s.indirectTexture=this._indirectTexture.toJSON(e),this._colorsTexture!==null&&(s.colorsTexture=this._colorsTexture.toJSON(e)),this.boundingSphere!==null&&(s.boundingSphere=this.boundingSphere.toJSON()),this.boundingBox!==null&&(s.boundingBox=this.boundingBox.toJSON()));function r(a,c){return a[c.uuid]===void 0&&(a[c.uuid]=c.toJSON(e)),c.uuid}if(this.isScene)this.background&&(this.background.isColor?s.background=this.background.toJSON():this.background.isTexture&&(s.background=this.background.toJSON(e).uuid)),this.environment&&this.environment.isTexture&&this.environment.isRenderTargetTexture!==!0&&(s.environment=this.environment.toJSON(e).uuid);else if(this.isMesh||this.isLine||this.isPoints){s.geometry=r(e.geometries,this.geometry);const a=this.geometry.parameters;if(a!==void 0&&a.shapes!==void 0){const c=a.shapes;if(Array.isArray(c))for(let l=0,d=c.length;l<d;l++){const u=c[l];r(e.shapes,u)}else r(e.shapes,c)}}if(this.isSkinnedMesh&&(s.bindMode=this.bindMode,s.bindMatrix=this.bindMatrix.toArray(),this.skeleton!==void 0&&(r(e.skeletons,this.skeleton),s.skeleton=this.skeleton.uuid)),this.material!==void 0)if(Array.isArray(this.material)){const a=[];for(let c=0,l=this.material.length;c<l;c++)a.push(r(e.materials,this.material[c]));s.material=a}else s.material=r(e.materials,this.material);if(this.children.length>0){s.children=[];for(let a=0;a<this.children.length;a++)s.children.push(this.children[a].toJSON(e).object)}if(this.animations.length>0){s.animations=[];for(let a=0;a<this.animations.length;a++){const c=this.animations[a];s.animations.push(r(e.animations,c))}}if(t){const a=o(e.geometries),c=o(e.materials),l=o(e.textures),d=o(e.images),u=o(e.shapes),h=o(e.skeletons),f=o(e.animations),g=o(e.nodes);a.length>0&&(n.geometries=a),c.length>0&&(n.materials=c),l.length>0&&(n.textures=l),d.length>0&&(n.images=d),u.length>0&&(n.shapes=u),h.length>0&&(n.skeletons=h),f.length>0&&(n.animations=f),g.length>0&&(n.nodes=g)}return n.object=s,n;function o(a){const c=[];for(const l in a){const d=a[l];delete d.metadata,c.push(d)}return c}}clone(e){return new this.constructor().copy(this,e)}copy(e,t=!0){if(this.name=e.name,this.up.copy(e.up),this.position.copy(e.position),this.rotation.order=e.rotation.order,this.quaternion.copy(e.quaternion),this.scale.copy(e.scale),this.matrix.copy(e.matrix),this.matrixWorld.copy(e.matrixWorld),this.matrixAutoUpdate=e.matrixAutoUpdate,this.matrixWorldAutoUpdate=e.matrixWorldAutoUpdate,this.matrixWorldNeedsUpdate=e.matrixWorldNeedsUpdate,this.layers.mask=e.layers.mask,this.visible=e.visible,this.castShadow=e.castShadow,this.receiveShadow=e.receiveShadow,this.frustumCulled=e.frustumCulled,this.renderOrder=e.renderOrder,this.animations=e.animations.slice(),this.userData=JSON.parse(JSON.stringify(e.userData)),t===!0)for(let n=0;n<e.children.length;n++){const s=e.children[n];this.add(s.clone())}return this}}yt.DEFAULT_UP=new B(0,1,0);yt.DEFAULT_MATRIX_AUTO_UPDATE=!0;yt.DEFAULT_MATRIX_WORLD_AUTO_UPDATE=!0;const an=new B,Rn=new B,Fo=new B,wn=new B,Ui=new B,Fi=new B,Ol=new B,Oo=new B,Bo=new B,ko=new B,zo=new lt,Ho=new lt,Go=new lt;class tn{constructor(e=new B,t=new B,n=new B){this.a=e,this.b=t,this.c=n}static getNormal(e,t,n,s){s.subVectors(n,t),an.subVectors(e,t),s.cross(an);const r=s.lengthSq();return r>0?s.multiplyScalar(1/Math.sqrt(r)):s.set(0,0,0)}static getBarycoord(e,t,n,s,r){an.subVectors(s,t),Rn.subVectors(n,t),Fo.subVectors(e,t);const o=an.dot(an),a=an.dot(Rn),c=an.dot(Fo),l=Rn.dot(Rn),d=Rn.dot(Fo),u=o*l-a*a;if(u===0)return r.set(0,0,0),null;const h=1/u,f=(l*c-a*d)*h,g=(o*d-a*c)*h;return r.set(1-f-g,g,f)}static containsPoint(e,t,n,s){return this.getBarycoord(e,t,n,s,wn)===null?!1:wn.x>=0&&wn.y>=0&&wn.x+wn.y<=1}static getInterpolation(e,t,n,s,r,o,a,c){return this.getBarycoord(e,t,n,s,wn)===null?(c.x=0,c.y=0,"z"in c&&(c.z=0),"w"in c&&(c.w=0),null):(c.setScalar(0),c.addScaledVector(r,wn.x),c.addScaledVector(o,wn.y),c.addScaledVector(a,wn.z),c)}static getInterpolatedAttribute(e,t,n,s,r,o){return zo.setScalar(0),Ho.setScalar(0),Go.setScalar(0),zo.fromBufferAttribute(e,t),Ho.fromBufferAttribute(e,n),Go.fromBufferAttribute(e,s),o.setScalar(0),o.addScaledVector(zo,r.x),o.addScaledVector(Ho,r.y),o.addScaledVector(Go,r.z),o}static isFrontFacing(e,t,n,s){return an.subVectors(n,t),Rn.subVectors(e,t),an.cross(Rn).dot(s)<0}set(e,t,n){return this.a.copy(e),this.b.copy(t),this.c.copy(n),this}setFromPointsAndIndices(e,t,n,s){return this.a.copy(e[t]),this.b.copy(e[n]),this.c.copy(e[s]),this}setFromAttributeAndIndices(e,t,n,s){return this.a.fromBufferAttribute(e,t),this.b.fromBufferAttribute(e,n),this.c.fromBufferAttribute(e,s),this}clone(){return new this.constructor().copy(this)}copy(e){return this.a.copy(e.a),this.b.copy(e.b),this.c.copy(e.c),this}getArea(){return an.subVectors(this.c,this.b),Rn.subVectors(this.a,this.b),an.cross(Rn).length()*.5}getMidpoint(e){return e.addVectors(this.a,this.b).add(this.c).multiplyScalar(1/3)}getNormal(e){return tn.getNormal(this.a,this.b,this.c,e)}getPlane(e){return e.setFromCoplanarPoints(this.a,this.b,this.c)}getBarycoord(e,t){return tn.getBarycoord(e,this.a,this.b,this.c,t)}getInterpolation(e,t,n,s,r){return tn.getInterpolation(e,this.a,this.b,this.c,t,n,s,r)}containsPoint(e){return tn.containsPoint(e,this.a,this.b,this.c)}isFrontFacing(e){return tn.isFrontFacing(this.a,this.b,this.c,e)}intersectsBox(e){return e.intersectsTriangle(this)}closestPointToPoint(e,t){const n=this.a,s=this.b,r=this.c;let o,a;Ui.subVectors(s,n),Fi.subVectors(r,n),Oo.subVectors(e,n);const c=Ui.dot(Oo),l=Fi.dot(Oo);if(c<=0&&l<=0)return t.copy(n);Bo.subVectors(e,s);const d=Ui.dot(Bo),u=Fi.dot(Bo);if(d>=0&&u<=d)return t.copy(s);const h=c*u-d*l;if(h<=0&&c>=0&&d<=0)return o=c/(c-d),t.copy(n).addScaledVector(Ui,o);ko.subVectors(e,r);const f=Ui.dot(ko),g=Fi.dot(ko);if(g>=0&&f<=g)return t.copy(r);const _=f*l-c*g;if(_<=0&&l>=0&&g<=0)return a=l/(l-g),t.copy(n).addScaledVector(Fi,a);const m=d*g-f*u;if(m<=0&&u-d>=0&&f-g>=0)return Ol.subVectors(r,s),a=(u-d)/(u-d+(f-g)),t.copy(s).addScaledVector(Ol,a);const p=1/(m+_+h);return o=_*p,a=h*p,t.copy(n).addScaledVector(Ui,o).addScaledVector(Fi,a)}equals(e){return e.a.equals(this.a)&&e.b.equals(this.b)&&e.c.equals(this.c)}}const Wh={aliceblue:15792383,antiquewhite:16444375,aqua:65535,aquamarine:8388564,azure:15794175,beige:16119260,bisque:16770244,black:0,blanchedalmond:16772045,blue:255,blueviolet:9055202,brown:10824234,burlywood:14596231,cadetblue:6266528,chartreuse:8388352,chocolate:13789470,coral:16744272,cornflowerblue:6591981,cornsilk:16775388,crimson:14423100,cyan:65535,darkblue:139,darkcyan:35723,darkgoldenrod:12092939,darkgray:11119017,darkgreen:25600,darkgrey:11119017,darkkhaki:12433259,darkmagenta:9109643,darkolivegreen:5597999,darkorange:16747520,darkorchid:10040012,darkred:9109504,darksalmon:15308410,darkseagreen:9419919,darkslateblue:4734347,darkslategray:3100495,darkslategrey:3100495,darkturquoise:52945,darkviolet:9699539,deeppink:16716947,deepskyblue:49151,dimgray:6908265,dimgrey:6908265,dodgerblue:2003199,firebrick:11674146,floralwhite:16775920,forestgreen:2263842,fuchsia:16711935,gainsboro:14474460,ghostwhite:16316671,gold:16766720,goldenrod:14329120,gray:8421504,green:32768,greenyellow:11403055,grey:8421504,honeydew:15794160,hotpink:16738740,indianred:13458524,indigo:4915330,ivory:16777200,khaki:15787660,lavender:15132410,lavenderblush:16773365,lawngreen:8190976,lemonchiffon:16775885,lightblue:11393254,lightcoral:15761536,lightcyan:14745599,lightgoldenrodyellow:16448210,lightgray:13882323,lightgreen:9498256,lightgrey:13882323,lightpink:16758465,lightsalmon:16752762,lightseagreen:2142890,lightskyblue:8900346,lightslategray:7833753,lightslategrey:7833753,lightsteelblue:11584734,lightyellow:16777184,lime:65280,limegreen:3329330,linen:16445670,magenta:16711935,maroon:8388608,mediumaquamarine:6737322,mediumblue:205,mediumorchid:12211667,mediumpurple:9662683,mediumseagreen:3978097,mediumslateblue:8087790,mediumspringgreen:64154,mediumturquoise:4772300,mediumvioletred:13047173,midnightblue:1644912,mintcream:16121850,mistyrose:16770273,moccasin:16770229,navajowhite:16768685,navy:128,oldlace:16643558,olive:8421376,olivedrab:7048739,orange:16753920,orangered:16729344,orchid:14315734,palegoldenrod:15657130,palegreen:10025880,paleturquoise:11529966,palevioletred:14381203,papayawhip:16773077,peachpuff:16767673,peru:13468991,pink:16761035,plum:14524637,powderblue:11591910,purple:8388736,rebeccapurple:6697881,red:16711680,rosybrown:12357519,royalblue:4286945,saddlebrown:9127187,salmon:16416882,sandybrown:16032864,seagreen:3050327,seashell:16774638,sienna:10506797,silver:12632256,skyblue:8900331,slateblue:6970061,slategray:7372944,slategrey:7372944,snow:16775930,springgreen:65407,steelblue:4620980,tan:13808780,teal:32896,thistle:14204888,tomato:16737095,turquoise:4251856,violet:15631086,wheat:16113331,white:16777215,whitesmoke:16119285,yellow:16776960,yellowgreen:10145074},Vn={h:0,s:0,l:0},rr={h:0,s:0,l:0};function Vo(i,e,t){return t<0&&(t+=1),t>1&&(t-=1),t<1/6?i+(e-i)*6*t:t<1/2?e:t<2/3?i+(e-i)*6*(2/3-t):i}class Oe{constructor(e,t,n){return this.isColor=!0,this.r=1,this.g=1,this.b=1,this.set(e,t,n)}set(e,t,n){if(t===void 0&&n===void 0){const s=e;s&&s.isColor?this.copy(s):typeof s=="number"?this.setHex(s):typeof s=="string"&&this.setStyle(s)}else this.setRGB(e,t,n);return this}setScalar(e){return this.r=e,this.g=e,this.b=e,this}setHex(e,t=Ht){return e=Math.floor(e),this.r=(e>>16&255)/255,this.g=(e>>8&255)/255,this.b=(e&255)/255,tt.colorSpaceToWorking(this,t),this}setRGB(e,t,n,s=tt.workingColorSpace){return this.r=e,this.g=t,this.b=n,tt.colorSpaceToWorking(this,s),this}setHSL(e,t,n,s=tt.workingColorSpace){if(e=Nc(e,1),t=Ze(t,0,1),n=Ze(n,0,1),t===0)this.r=this.g=this.b=n;else{const r=n<=.5?n*(1+t):n+t-n*t,o=2*n-r;this.r=Vo(o,r,e+1/3),this.g=Vo(o,r,e),this.b=Vo(o,r,e-1/3)}return tt.colorSpaceToWorking(this,s),this}setStyle(e,t=Ht){function n(r){r!==void 0&&parseFloat(r)<1&&console.warn("THREE.Color: Alpha component of "+e+" will be ignored.")}let s;if(s=/^(\w+)\(([^\)]*)\)/.exec(e)){let r;const o=s[1],a=s[2];switch(o){case"rgb":case"rgba":if(r=/^\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(a))return n(r[4]),this.setRGB(Math.min(255,parseInt(r[1],10))/255,Math.min(255,parseInt(r[2],10))/255,Math.min(255,parseInt(r[3],10))/255,t);if(r=/^\s*(\d+)\%\s*,\s*(\d+)\%\s*,\s*(\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(a))return n(r[4]),this.setRGB(Math.min(100,parseInt(r[1],10))/100,Math.min(100,parseInt(r[2],10))/100,Math.min(100,parseInt(r[3],10))/100,t);break;case"hsl":case"hsla":if(r=/^\s*(\d*\.?\d+)\s*,\s*(\d*\.?\d+)\%\s*,\s*(\d*\.?\d+)\%\s*(?:,\s*(\d*\.?\d+)\s*)?$/.exec(a))return n(r[4]),this.setHSL(parseFloat(r[1])/360,parseFloat(r[2])/100,parseFloat(r[3])/100,t);break;default:console.warn("THREE.Color: Unknown color model "+e)}}else if(s=/^\#([A-Fa-f\d]+)$/.exec(e)){const r=s[1],o=r.length;if(o===3)return this.setRGB(parseInt(r.charAt(0),16)/15,parseInt(r.charAt(1),16)/15,parseInt(r.charAt(2),16)/15,t);if(o===6)return this.setHex(parseInt(r,16),t);console.warn("THREE.Color: Invalid hex color "+e)}else if(e&&e.length>0)return this.setColorName(e,t);return this}setColorName(e,t=Ht){const n=Wh[e.toLowerCase()];return n!==void 0?this.setHex(n,t):console.warn("THREE.Color: Unknown color "+e),this}clone(){return new this.constructor(this.r,this.g,this.b)}copy(e){return this.r=e.r,this.g=e.g,this.b=e.b,this}copySRGBToLinear(e){return this.r=Fn(e.r),this.g=Fn(e.g),this.b=Fn(e.b),this}copyLinearToSRGB(e){return this.r=es(e.r),this.g=es(e.g),this.b=es(e.b),this}convertSRGBToLinear(){return this.copySRGBToLinear(this),this}convertLinearToSRGB(){return this.copyLinearToSRGB(this),this}getHex(e=Ht){return tt.workingToColorSpace(Lt.copy(this),e),Math.round(Ze(Lt.r*255,0,255))*65536+Math.round(Ze(Lt.g*255,0,255))*256+Math.round(Ze(Lt.b*255,0,255))}getHexString(e=Ht){return("000000"+this.getHex(e).toString(16)).slice(-6)}getHSL(e,t=tt.workingColorSpace){tt.workingToColorSpace(Lt.copy(this),t);const n=Lt.r,s=Lt.g,r=Lt.b,o=Math.max(n,s,r),a=Math.min(n,s,r);let c,l;const d=(a+o)/2;if(a===o)c=0,l=0;else{const u=o-a;switch(l=d<=.5?u/(o+a):u/(2-o-a),o){case n:c=(s-r)/u+(s<r?6:0);break;case s:c=(r-n)/u+2;break;case r:c=(n-s)/u+4;break}c/=6}return e.h=c,e.s=l,e.l=d,e}getRGB(e,t=tt.workingColorSpace){return tt.workingToColorSpace(Lt.copy(this),t),e.r=Lt.r,e.g=Lt.g,e.b=Lt.b,e}getStyle(e=Ht){tt.workingToColorSpace(Lt.copy(this),e);const t=Lt.r,n=Lt.g,s=Lt.b;return e!==Ht?`color(${e} ${t.toFixed(3)} ${n.toFixed(3)} ${s.toFixed(3)})`:`rgb(${Math.round(t*255)},${Math.round(n*255)},${Math.round(s*255)})`}offsetHSL(e,t,n){return this.getHSL(Vn),this.setHSL(Vn.h+e,Vn.s+t,Vn.l+n)}add(e){return this.r+=e.r,this.g+=e.g,this.b+=e.b,this}addColors(e,t){return this.r=e.r+t.r,this.g=e.g+t.g,this.b=e.b+t.b,this}addScalar(e){return this.r+=e,this.g+=e,this.b+=e,this}sub(e){return this.r=Math.max(0,this.r-e.r),this.g=Math.max(0,this.g-e.g),this.b=Math.max(0,this.b-e.b),this}multiply(e){return this.r*=e.r,this.g*=e.g,this.b*=e.b,this}multiplyScalar(e){return this.r*=e,this.g*=e,this.b*=e,this}lerp(e,t){return this.r+=(e.r-this.r)*t,this.g+=(e.g-this.g)*t,this.b+=(e.b-this.b)*t,this}lerpColors(e,t,n){return this.r=e.r+(t.r-e.r)*n,this.g=e.g+(t.g-e.g)*n,this.b=e.b+(t.b-e.b)*n,this}lerpHSL(e,t){this.getHSL(Vn),e.getHSL(rr);const n=Is(Vn.h,rr.h,t),s=Is(Vn.s,rr.s,t),r=Is(Vn.l,rr.l,t);return this.setHSL(n,s,r),this}setFromVector3(e){return this.r=e.x,this.g=e.y,this.b=e.z,this}applyMatrix3(e){const t=this.r,n=this.g,s=this.b,r=e.elements;return this.r=r[0]*t+r[3]*n+r[6]*s,this.g=r[1]*t+r[4]*n+r[7]*s,this.b=r[2]*t+r[5]*n+r[8]*s,this}equals(e){return e.r===this.r&&e.g===this.g&&e.b===this.b}fromArray(e,t=0){return this.r=e[t],this.g=e[t+1],this.b=e[t+2],this}toArray(e=[],t=0){return e[t]=this.r,e[t+1]=this.g,e[t+2]=this.b,e}fromBufferAttribute(e,t){return this.r=e.getX(t),this.g=e.getY(t),this.b=e.getZ(t),this}toJSON(){return this.getHex()}*[Symbol.iterator](){yield this.r,yield this.g,yield this.b}}const Lt=new Oe;Oe.NAMES=Wh;let ag=0;class ii extends us{constructor(){super(),this.isMaterial=!0,Object.defineProperty(this,"id",{value:ag++}),this.uuid=Un(),this.name="",this.type="Material",this.blending=Ji,this.side=ti,this.vertexColors=!1,this.opacity=1,this.transparent=!1,this.alphaHash=!1,this.blendSrc=Ra,this.blendDst=wa,this.blendEquation=pi,this.blendSrcAlpha=null,this.blendDstAlpha=null,this.blendEquationAlpha=null,this.blendColor=new Oe(0,0,0),this.blendAlpha=0,this.depthFunc=is,this.depthTest=!0,this.depthWrite=!0,this.stencilWriteMask=255,this.stencilFunc=bl,this.stencilRef=0,this.stencilFuncMask=255,this.stencilFail=Ci,this.stencilZFail=Ci,this.stencilZPass=Ci,this.stencilWrite=!1,this.clippingPlanes=null,this.clipIntersection=!1,this.clipShadows=!1,this.shadowSide=null,this.colorWrite=!0,this.precision=null,this.polygonOffset=!1,this.polygonOffsetFactor=0,this.polygonOffsetUnits=0,this.dithering=!1,this.alphaToCoverage=!1,this.premultipliedAlpha=!1,this.forceSinglePass=!1,this.allowOverride=!0,this.visible=!0,this.toneMapped=!0,this.userData={},this.version=0,this._alphaTest=0}get alphaTest(){return this._alphaTest}set alphaTest(e){this._alphaTest>0!=e>0&&this.version++,this._alphaTest=e}onBeforeRender(){}onBeforeCompile(){}customProgramCacheKey(){return this.onBeforeCompile.toString()}setValues(e){if(e!==void 0)for(const t in e){const n=e[t];if(n===void 0){console.warn(`THREE.Material: parameter '${t}' has value of undefined.`);continue}const s=this[t];if(s===void 0){console.warn(`THREE.Material: '${t}' is not a property of THREE.${this.type}.`);continue}s&&s.isColor?s.set(n):s&&s.isVector3&&n&&n.isVector3?s.copy(n):this[t]=n}}toJSON(e){const t=e===void 0||typeof e=="string";t&&(e={textures:{},images:{}});const n={metadata:{version:4.7,type:"Material",generator:"Material.toJSON"}};n.uuid=this.uuid,n.type=this.type,this.name!==""&&(n.name=this.name),this.color&&this.color.isColor&&(n.color=this.color.getHex()),this.roughness!==void 0&&(n.roughness=this.roughness),this.metalness!==void 0&&(n.metalness=this.metalness),this.sheen!==void 0&&(n.sheen=this.sheen),this.sheenColor&&this.sheenColor.isColor&&(n.sheenColor=this.sheenColor.getHex()),this.sheenRoughness!==void 0&&(n.sheenRoughness=this.sheenRoughness),this.emissive&&this.emissive.isColor&&(n.emissive=this.emissive.getHex()),this.emissiveIntensity!==void 0&&this.emissiveIntensity!==1&&(n.emissiveIntensity=this.emissiveIntensity),this.specular&&this.specular.isColor&&(n.specular=this.specular.getHex()),this.specularIntensity!==void 0&&(n.specularIntensity=this.specularIntensity),this.specularColor&&this.specularColor.isColor&&(n.specularColor=this.specularColor.getHex()),this.shininess!==void 0&&(n.shininess=this.shininess),this.clearcoat!==void 0&&(n.clearcoat=this.clearcoat),this.clearcoatRoughness!==void 0&&(n.clearcoatRoughness=this.clearcoatRoughness),this.clearcoatMap&&this.clearcoatMap.isTexture&&(n.clearcoatMap=this.clearcoatMap.toJSON(e).uuid),this.clearcoatRoughnessMap&&this.clearcoatRoughnessMap.isTexture&&(n.clearcoatRoughnessMap=this.clearcoatRoughnessMap.toJSON(e).uuid),this.clearcoatNormalMap&&this.clearcoatNormalMap.isTexture&&(n.clearcoatNormalMap=this.clearcoatNormalMap.toJSON(e).uuid,n.clearcoatNormalScale=this.clearcoatNormalScale.toArray()),this.dispersion!==void 0&&(n.dispersion=this.dispersion),this.iridescence!==void 0&&(n.iridescence=this.iridescence),this.iridescenceIOR!==void 0&&(n.iridescenceIOR=this.iridescenceIOR),this.iridescenceThicknessRange!==void 0&&(n.iridescenceThicknessRange=this.iridescenceThicknessRange),this.iridescenceMap&&this.iridescenceMap.isTexture&&(n.iridescenceMap=this.iridescenceMap.toJSON(e).uuid),this.iridescenceThicknessMap&&this.iridescenceThicknessMap.isTexture&&(n.iridescenceThicknessMap=this.iridescenceThicknessMap.toJSON(e).uuid),this.anisotropy!==void 0&&(n.anisotropy=this.anisotropy),this.anisotropyRotation!==void 0&&(n.anisotropyRotation=this.anisotropyRotation),this.anisotropyMap&&this.anisotropyMap.isTexture&&(n.anisotropyMap=this.anisotropyMap.toJSON(e).uuid),this.map&&this.map.isTexture&&(n.map=this.map.toJSON(e).uuid),this.matcap&&this.matcap.isTexture&&(n.matcap=this.matcap.toJSON(e).uuid),this.alphaMap&&this.alphaMap.isTexture&&(n.alphaMap=this.alphaMap.toJSON(e).uuid),this.lightMap&&this.lightMap.isTexture&&(n.lightMap=this.lightMap.toJSON(e).uuid,n.lightMapIntensity=this.lightMapIntensity),this.aoMap&&this.aoMap.isTexture&&(n.aoMap=this.aoMap.toJSON(e).uuid,n.aoMapIntensity=this.aoMapIntensity),this.bumpMap&&this.bumpMap.isTexture&&(n.bumpMap=this.bumpMap.toJSON(e).uuid,n.bumpScale=this.bumpScale),this.normalMap&&this.normalMap.isTexture&&(n.normalMap=this.normalMap.toJSON(e).uuid,n.normalMapType=this.normalMapType,n.normalScale=this.normalScale.toArray()),this.displacementMap&&this.displacementMap.isTexture&&(n.displacementMap=this.displacementMap.toJSON(e).uuid,n.displacementScale=this.displacementScale,n.displacementBias=this.displacementBias),this.roughnessMap&&this.roughnessMap.isTexture&&(n.roughnessMap=this.roughnessMap.toJSON(e).uuid),this.metalnessMap&&this.metalnessMap.isTexture&&(n.metalnessMap=this.metalnessMap.toJSON(e).uuid),this.emissiveMap&&this.emissiveMap.isTexture&&(n.emissiveMap=this.emissiveMap.toJSON(e).uuid),this.specularMap&&this.specularMap.isTexture&&(n.specularMap=this.specularMap.toJSON(e).uuid),this.specularIntensityMap&&this.specularIntensityMap.isTexture&&(n.specularIntensityMap=this.specularIntensityMap.toJSON(e).uuid),this.specularColorMap&&this.specularColorMap.isTexture&&(n.specularColorMap=this.specularColorMap.toJSON(e).uuid),this.envMap&&this.envMap.isTexture&&(n.envMap=this.envMap.toJSON(e).uuid,this.combine!==void 0&&(n.combine=this.combine)),this.envMapRotation!==void 0&&(n.envMapRotation=this.envMapRotation.toArray()),this.envMapIntensity!==void 0&&(n.envMapIntensity=this.envMapIntensity),this.reflectivity!==void 0&&(n.reflectivity=this.reflectivity),this.refractionRatio!==void 0&&(n.refractionRatio=this.refractionRatio),this.gradientMap&&this.gradientMap.isTexture&&(n.gradientMap=this.gradientMap.toJSON(e).uuid),this.transmission!==void 0&&(n.transmission=this.transmission),this.transmissionMap&&this.transmissionMap.isTexture&&(n.transmissionMap=this.transmissionMap.toJSON(e).uuid),this.thickness!==void 0&&(n.thickness=this.thickness),this.thicknessMap&&this.thicknessMap.isTexture&&(n.thicknessMap=this.thicknessMap.toJSON(e).uuid),this.attenuationDistance!==void 0&&this.attenuationDistance!==1/0&&(n.attenuationDistance=this.attenuationDistance),this.attenuationColor!==void 0&&(n.attenuationColor=this.attenuationColor.getHex()),this.size!==void 0&&(n.size=this.size),this.shadowSide!==null&&(n.shadowSide=this.shadowSide),this.sizeAttenuation!==void 0&&(n.sizeAttenuation=this.sizeAttenuation),this.blending!==Ji&&(n.blending=this.blending),this.side!==ti&&(n.side=this.side),this.vertexColors===!0&&(n.vertexColors=!0),this.opacity<1&&(n.opacity=this.opacity),this.transparent===!0&&(n.transparent=!0),this.blendSrc!==Ra&&(n.blendSrc=this.blendSrc),this.blendDst!==wa&&(n.blendDst=this.blendDst),this.blendEquation!==pi&&(n.blendEquation=this.blendEquation),this.blendSrcAlpha!==null&&(n.blendSrcAlpha=this.blendSrcAlpha),this.blendDstAlpha!==null&&(n.blendDstAlpha=this.blendDstAlpha),this.blendEquationAlpha!==null&&(n.blendEquationAlpha=this.blendEquationAlpha),this.blendColor&&this.blendColor.isColor&&(n.blendColor=this.blendColor.getHex()),this.blendAlpha!==0&&(n.blendAlpha=this.blendAlpha),this.depthFunc!==is&&(n.depthFunc=this.depthFunc),this.depthTest===!1&&(n.depthTest=this.depthTest),this.depthWrite===!1&&(n.depthWrite=this.depthWrite),this.colorWrite===!1&&(n.colorWrite=this.colorWrite),this.stencilWriteMask!==255&&(n.stencilWriteMask=this.stencilWriteMask),this.stencilFunc!==bl&&(n.stencilFunc=this.stencilFunc),this.stencilRef!==0&&(n.stencilRef=this.stencilRef),this.stencilFuncMask!==255&&(n.stencilFuncMask=this.stencilFuncMask),this.stencilFail!==Ci&&(n.stencilFail=this.stencilFail),this.stencilZFail!==Ci&&(n.stencilZFail=this.stencilZFail),this.stencilZPass!==Ci&&(n.stencilZPass=this.stencilZPass),this.stencilWrite===!0&&(n.stencilWrite=this.stencilWrite),this.rotation!==void 0&&this.rotation!==0&&(n.rotation=this.rotation),this.polygonOffset===!0&&(n.polygonOffset=!0),this.polygonOffsetFactor!==0&&(n.polygonOffsetFactor=this.polygonOffsetFactor),this.polygonOffsetUnits!==0&&(n.polygonOffsetUnits=this.polygonOffsetUnits),this.linewidth!==void 0&&this.linewidth!==1&&(n.linewidth=this.linewidth),this.dashSize!==void 0&&(n.dashSize=this.dashSize),this.gapSize!==void 0&&(n.gapSize=this.gapSize),this.scale!==void 0&&(n.scale=this.scale),this.dithering===!0&&(n.dithering=!0),this.alphaTest>0&&(n.alphaTest=this.alphaTest),this.alphaHash===!0&&(n.alphaHash=!0),this.alphaToCoverage===!0&&(n.alphaToCoverage=!0),this.premultipliedAlpha===!0&&(n.premultipliedAlpha=!0),this.forceSinglePass===!0&&(n.forceSinglePass=!0),this.wireframe===!0&&(n.wireframe=!0),this.wireframeLinewidth>1&&(n.wireframeLinewidth=this.wireframeLinewidth),this.wireframeLinecap!=="round"&&(n.wireframeLinecap=this.wireframeLinecap),this.wireframeLinejoin!=="round"&&(n.wireframeLinejoin=this.wireframeLinejoin),this.flatShading===!0&&(n.flatShading=!0),this.visible===!1&&(n.visible=!1),this.toneMapped===!1&&(n.toneMapped=!1),this.fog===!1&&(n.fog=!1),Object.keys(this.userData).length>0&&(n.userData=this.userData);function s(r){const o=[];for(const a in r){const c=r[a];delete c.metadata,o.push(c)}return o}if(t){const r=s(e.textures),o=s(e.images);r.length>0&&(n.textures=r),o.length>0&&(n.images=o)}return n}clone(){return new this.constructor().copy(this)}copy(e){this.name=e.name,this.blending=e.blending,this.side=e.side,this.vertexColors=e.vertexColors,this.opacity=e.opacity,this.transparent=e.transparent,this.blendSrc=e.blendSrc,this.blendDst=e.blendDst,this.blendEquation=e.blendEquation,this.blendSrcAlpha=e.blendSrcAlpha,this.blendDstAlpha=e.blendDstAlpha,this.blendEquationAlpha=e.blendEquationAlpha,this.blendColor.copy(e.blendColor),this.blendAlpha=e.blendAlpha,this.depthFunc=e.depthFunc,this.depthTest=e.depthTest,this.depthWrite=e.depthWrite,this.stencilWriteMask=e.stencilWriteMask,this.stencilFunc=e.stencilFunc,this.stencilRef=e.stencilRef,this.stencilFuncMask=e.stencilFuncMask,this.stencilFail=e.stencilFail,this.stencilZFail=e.stencilZFail,this.stencilZPass=e.stencilZPass,this.stencilWrite=e.stencilWrite;const t=e.clippingPlanes;let n=null;if(t!==null){const s=t.length;n=new Array(s);for(let r=0;r!==s;++r)n[r]=t[r].clone()}return this.clippingPlanes=n,this.clipIntersection=e.clipIntersection,this.clipShadows=e.clipShadows,this.shadowSide=e.shadowSide,this.colorWrite=e.colorWrite,this.precision=e.precision,this.polygonOffset=e.polygonOffset,this.polygonOffsetFactor=e.polygonOffsetFactor,this.polygonOffsetUnits=e.polygonOffsetUnits,this.dithering=e.dithering,this.alphaTest=e.alphaTest,this.alphaHash=e.alphaHash,this.alphaToCoverage=e.alphaToCoverage,this.premultipliedAlpha=e.premultipliedAlpha,this.forceSinglePass=e.forceSinglePass,this.visible=e.visible,this.toneMapped=e.toneMapped,this.userData=JSON.parse(JSON.stringify(e.userData)),this}dispose(){this.dispatchEvent({type:"dispose"})}set needsUpdate(e){e===!0&&this.version++}}class Si extends ii{constructor(e){super(),this.isMeshBasicMaterial=!0,this.type="MeshBasicMaterial",this.color=new Oe(16777215),this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.specularMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Sn,this.combine=Ph,this.reflectivity=1,this.refractionRatio=.98,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.specularMap=e.specularMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.combine=e.combine,this.reflectivity=e.reflectivity,this.refractionRatio=e.refractionRatio,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.fog=e.fog,this}}const _t=new B,or=new Ge;let cg=0;class gt{constructor(e,t,n=!1){if(Array.isArray(e))throw new TypeError("THREE.BufferAttribute: array should be a Typed Array.");this.isBufferAttribute=!0,Object.defineProperty(this,"id",{value:cg++}),this.name="",this.array=e,this.itemSize=t,this.count=e!==void 0?e.length/t:0,this.normalized=n,this.usage=fc,this.updateRanges=[],this.gpuType=_n,this.version=0}onUploadCallback(){}set needsUpdate(e){e===!0&&this.version++}setUsage(e){return this.usage=e,this}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}copy(e){return this.name=e.name,this.array=new e.array.constructor(e.array),this.itemSize=e.itemSize,this.count=e.count,this.normalized=e.normalized,this.usage=e.usage,this.gpuType=e.gpuType,this}copyAt(e,t,n){e*=this.itemSize,n*=t.itemSize;for(let s=0,r=this.itemSize;s<r;s++)this.array[e+s]=t.array[n+s];return this}copyArray(e){return this.array.set(e),this}applyMatrix3(e){if(this.itemSize===2)for(let t=0,n=this.count;t<n;t++)or.fromBufferAttribute(this,t),or.applyMatrix3(e),this.setXY(t,or.x,or.y);else if(this.itemSize===3)for(let t=0,n=this.count;t<n;t++)_t.fromBufferAttribute(this,t),_t.applyMatrix3(e),this.setXYZ(t,_t.x,_t.y,_t.z);return this}applyMatrix4(e){for(let t=0,n=this.count;t<n;t++)_t.fromBufferAttribute(this,t),_t.applyMatrix4(e),this.setXYZ(t,_t.x,_t.y,_t.z);return this}applyNormalMatrix(e){for(let t=0,n=this.count;t<n;t++)_t.fromBufferAttribute(this,t),_t.applyNormalMatrix(e),this.setXYZ(t,_t.x,_t.y,_t.z);return this}transformDirection(e){for(let t=0,n=this.count;t<n;t++)_t.fromBufferAttribute(this,t),_t.transformDirection(e),this.setXYZ(t,_t.x,_t.y,_t.z);return this}set(e,t=0){return this.array.set(e,t),this}getComponent(e,t){let n=this.array[e*this.itemSize+t];return this.normalized&&(n=un(n,this.array)),n}setComponent(e,t,n){return this.normalized&&(n=ot(n,this.array)),this.array[e*this.itemSize+t]=n,this}getX(e){let t=this.array[e*this.itemSize];return this.normalized&&(t=un(t,this.array)),t}setX(e,t){return this.normalized&&(t=ot(t,this.array)),this.array[e*this.itemSize]=t,this}getY(e){let t=this.array[e*this.itemSize+1];return this.normalized&&(t=un(t,this.array)),t}setY(e,t){return this.normalized&&(t=ot(t,this.array)),this.array[e*this.itemSize+1]=t,this}getZ(e){let t=this.array[e*this.itemSize+2];return this.normalized&&(t=un(t,this.array)),t}setZ(e,t){return this.normalized&&(t=ot(t,this.array)),this.array[e*this.itemSize+2]=t,this}getW(e){let t=this.array[e*this.itemSize+3];return this.normalized&&(t=un(t,this.array)),t}setW(e,t){return this.normalized&&(t=ot(t,this.array)),this.array[e*this.itemSize+3]=t,this}setXY(e,t,n){return e*=this.itemSize,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array)),this.array[e+0]=t,this.array[e+1]=n,this}setXYZ(e,t,n,s){return e*=this.itemSize,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array),s=ot(s,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=s,this}setXYZW(e,t,n,s,r){return e*=this.itemSize,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array),s=ot(s,this.array),r=ot(r,this.array)),this.array[e+0]=t,this.array[e+1]=n,this.array[e+2]=s,this.array[e+3]=r,this}onUpload(e){return this.onUploadCallback=e,this}clone(){return new this.constructor(this.array,this.itemSize).copy(this)}toJSON(){const e={itemSize:this.itemSize,type:this.array.constructor.name,array:Array.from(this.array),normalized:this.normalized};return this.name!==""&&(e.name=this.name),this.usage!==fc&&(e.usage=this.usage),e}}class Xh extends gt{constructor(e,t,n){super(new Uint16Array(e),t,n)}}class qh extends gt{constructor(e,t,n){super(new Uint32Array(e),t,n)}}class dt extends gt{constructor(e,t,n){super(new Float32Array(e),t,n)}}let lg=0;const Jt=new nt,Wo=new yt,Oi=new B,Yt=new bn,ys=new bn,bt=new B;class ht extends us{constructor(){super(),this.isBufferGeometry=!0,Object.defineProperty(this,"id",{value:lg++}),this.uuid=Un(),this.name="",this.type="BufferGeometry",this.index=null,this.indirect=null,this.attributes={},this.morphAttributes={},this.morphTargetsRelative=!1,this.groups=[],this.boundingBox=null,this.boundingSphere=null,this.drawRange={start:0,count:1/0},this.userData={}}getIndex(){return this.index}setIndex(e){return Array.isArray(e)?this.index=new(Gh(e)?qh:Xh)(e,1):this.index=e,this}setIndirect(e){return this.indirect=e,this}getIndirect(){return this.indirect}getAttribute(e){return this.attributes[e]}setAttribute(e,t){return this.attributes[e]=t,this}deleteAttribute(e){return delete this.attributes[e],this}hasAttribute(e){return this.attributes[e]!==void 0}addGroup(e,t,n=0){this.groups.push({start:e,count:t,materialIndex:n})}clearGroups(){this.groups=[]}setDrawRange(e,t){this.drawRange.start=e,this.drawRange.count=t}applyMatrix4(e){const t=this.attributes.position;t!==void 0&&(t.applyMatrix4(e),t.needsUpdate=!0);const n=this.attributes.normal;if(n!==void 0){const r=new Ve().getNormalMatrix(e);n.applyNormalMatrix(r),n.needsUpdate=!0}const s=this.attributes.tangent;return s!==void 0&&(s.transformDirection(e),s.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}applyQuaternion(e){return Jt.makeRotationFromQuaternion(e),this.applyMatrix4(Jt),this}rotateX(e){return Jt.makeRotationX(e),this.applyMatrix4(Jt),this}rotateY(e){return Jt.makeRotationY(e),this.applyMatrix4(Jt),this}rotateZ(e){return Jt.makeRotationZ(e),this.applyMatrix4(Jt),this}translate(e,t,n){return Jt.makeTranslation(e,t,n),this.applyMatrix4(Jt),this}scale(e,t,n){return Jt.makeScale(e,t,n),this.applyMatrix4(Jt),this}lookAt(e){return Wo.lookAt(e),Wo.updateMatrix(),this.applyMatrix4(Wo.matrix),this}center(){return this.computeBoundingBox(),this.boundingBox.getCenter(Oi).negate(),this.translate(Oi.x,Oi.y,Oi.z),this}setFromPoints(e){const t=this.getAttribute("position");if(t===void 0){const n=[];for(let s=0,r=e.length;s<r;s++){const o=e[s];n.push(o.x,o.y,o.z||0)}this.setAttribute("position",new dt(n,3))}else{const n=Math.min(e.length,t.count);for(let s=0;s<n;s++){const r=e[s];t.setXYZ(s,r.x,r.y,r.z||0)}e.length>t.count&&console.warn("THREE.BufferGeometry: Buffer size too small for points data. Use .dispose() and create a new geometry."),t.needsUpdate=!0}return this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new bn);const e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingBox(): GLBufferAttribute requires a manual bounding box.",this),this.boundingBox.set(new B(-1/0,-1/0,-1/0),new B(1/0,1/0,1/0));return}if(e!==void 0){if(this.boundingBox.setFromBufferAttribute(e),t)for(let n=0,s=t.length;n<s;n++){const r=t[n];Yt.setFromBufferAttribute(r),this.morphTargetsRelative?(bt.addVectors(this.boundingBox.min,Yt.min),this.boundingBox.expandByPoint(bt),bt.addVectors(this.boundingBox.max,Yt.max),this.boundingBox.expandByPoint(bt)):(this.boundingBox.expandByPoint(Yt.min),this.boundingBox.expandByPoint(Yt.max))}}else this.boundingBox.makeEmpty();(isNaN(this.boundingBox.min.x)||isNaN(this.boundingBox.min.y)||isNaN(this.boundingBox.min.z))&&console.error('THREE.BufferGeometry.computeBoundingBox(): Computed min/max have NaN values. The "position" attribute is likely to have NaN values.',this)}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new On);const e=this.attributes.position,t=this.morphAttributes.position;if(e&&e.isGLBufferAttribute){console.error("THREE.BufferGeometry.computeBoundingSphere(): GLBufferAttribute requires a manual bounding sphere.",this),this.boundingSphere.set(new B,1/0);return}if(e){const n=this.boundingSphere.center;if(Yt.setFromBufferAttribute(e),t)for(let r=0,o=t.length;r<o;r++){const a=t[r];ys.setFromBufferAttribute(a),this.morphTargetsRelative?(bt.addVectors(Yt.min,ys.min),Yt.expandByPoint(bt),bt.addVectors(Yt.max,ys.max),Yt.expandByPoint(bt)):(Yt.expandByPoint(ys.min),Yt.expandByPoint(ys.max))}Yt.getCenter(n);let s=0;for(let r=0,o=e.count;r<o;r++)bt.fromBufferAttribute(e,r),s=Math.max(s,n.distanceToSquared(bt));if(t)for(let r=0,o=t.length;r<o;r++){const a=t[r],c=this.morphTargetsRelative;for(let l=0,d=a.count;l<d;l++)bt.fromBufferAttribute(a,l),c&&(Oi.fromBufferAttribute(e,l),bt.add(Oi)),s=Math.max(s,n.distanceToSquared(bt))}this.boundingSphere.radius=Math.sqrt(s),isNaN(this.boundingSphere.radius)&&console.error('THREE.BufferGeometry.computeBoundingSphere(): Computed radius is NaN. The "position" attribute is likely to have NaN values.',this)}}computeTangents(){const e=this.index,t=this.attributes;if(e===null||t.position===void 0||t.normal===void 0||t.uv===void 0){console.error("THREE.BufferGeometry: .computeTangents() failed. Missing required attributes (index, position, normal or uv)");return}const n=t.position,s=t.normal,r=t.uv;this.hasAttribute("tangent")===!1&&this.setAttribute("tangent",new gt(new Float32Array(4*n.count),4));const o=this.getAttribute("tangent"),a=[],c=[];for(let I=0;I<n.count;I++)a[I]=new B,c[I]=new B;const l=new B,d=new B,u=new B,h=new Ge,f=new Ge,g=new Ge,_=new B,m=new B;function p(I,x,v){l.fromBufferAttribute(n,I),d.fromBufferAttribute(n,x),u.fromBufferAttribute(n,v),h.fromBufferAttribute(r,I),f.fromBufferAttribute(r,x),g.fromBufferAttribute(r,v),d.sub(l),u.sub(l),f.sub(h),g.sub(h);const b=1/(f.x*g.y-g.x*f.y);isFinite(b)&&(_.copy(d).multiplyScalar(g.y).addScaledVector(u,-f.y).multiplyScalar(b),m.copy(u).multiplyScalar(f.x).addScaledVector(d,-g.x).multiplyScalar(b),a[I].add(_),a[x].add(_),a[v].add(_),c[I].add(m),c[x].add(m),c[v].add(m))}let E=this.groups;E.length===0&&(E=[{start:0,count:e.count}]);for(let I=0,x=E.length;I<x;++I){const v=E[I],b=v.start,P=v.count;for(let N=b,k=b+P;N<k;N+=3)p(e.getX(N+0),e.getX(N+1),e.getX(N+2))}const S=new B,y=new B,A=new B,T=new B;function C(I){A.fromBufferAttribute(s,I),T.copy(A);const x=a[I];S.copy(x),S.sub(A.multiplyScalar(A.dot(x))).normalize(),y.crossVectors(T,x);const b=y.dot(c[I])<0?-1:1;o.setXYZW(I,S.x,S.y,S.z,b)}for(let I=0,x=E.length;I<x;++I){const v=E[I],b=v.start,P=v.count;for(let N=b,k=b+P;N<k;N+=3)C(e.getX(N+0)),C(e.getX(N+1)),C(e.getX(N+2))}}computeVertexNormals(){const e=this.index,t=this.getAttribute("position");if(t!==void 0){let n=this.getAttribute("normal");if(n===void 0)n=new gt(new Float32Array(t.count*3),3),this.setAttribute("normal",n);else for(let h=0,f=n.count;h<f;h++)n.setXYZ(h,0,0,0);const s=new B,r=new B,o=new B,a=new B,c=new B,l=new B,d=new B,u=new B;if(e)for(let h=0,f=e.count;h<f;h+=3){const g=e.getX(h+0),_=e.getX(h+1),m=e.getX(h+2);s.fromBufferAttribute(t,g),r.fromBufferAttribute(t,_),o.fromBufferAttribute(t,m),d.subVectors(o,r),u.subVectors(s,r),d.cross(u),a.fromBufferAttribute(n,g),c.fromBufferAttribute(n,_),l.fromBufferAttribute(n,m),a.add(d),c.add(d),l.add(d),n.setXYZ(g,a.x,a.y,a.z),n.setXYZ(_,c.x,c.y,c.z),n.setXYZ(m,l.x,l.y,l.z)}else for(let h=0,f=t.count;h<f;h+=3)s.fromBufferAttribute(t,h+0),r.fromBufferAttribute(t,h+1),o.fromBufferAttribute(t,h+2),d.subVectors(o,r),u.subVectors(s,r),d.cross(u),n.setXYZ(h+0,d.x,d.y,d.z),n.setXYZ(h+1,d.x,d.y,d.z),n.setXYZ(h+2,d.x,d.y,d.z);this.normalizeNormals(),n.needsUpdate=!0}}normalizeNormals(){const e=this.attributes.normal;for(let t=0,n=e.count;t<n;t++)bt.fromBufferAttribute(e,t),bt.normalize(),e.setXYZ(t,bt.x,bt.y,bt.z)}toNonIndexed(){function e(a,c){const l=a.array,d=a.itemSize,u=a.normalized,h=new l.constructor(c.length*d);let f=0,g=0;for(let _=0,m=c.length;_<m;_++){a.isInterleavedBufferAttribute?f=c[_]*a.data.stride+a.offset:f=c[_]*d;for(let p=0;p<d;p++)h[g++]=l[f++]}return new gt(h,d,u)}if(this.index===null)return console.warn("THREE.BufferGeometry.toNonIndexed(): BufferGeometry is already non-indexed."),this;const t=new ht,n=this.index.array,s=this.attributes;for(const a in s){const c=s[a],l=e(c,n);t.setAttribute(a,l)}const r=this.morphAttributes;for(const a in r){const c=[],l=r[a];for(let d=0,u=l.length;d<u;d++){const h=l[d],f=e(h,n);c.push(f)}t.morphAttributes[a]=c}t.morphTargetsRelative=this.morphTargetsRelative;const o=this.groups;for(let a=0,c=o.length;a<c;a++){const l=o[a];t.addGroup(l.start,l.count,l.materialIndex)}return t}toJSON(){const e={metadata:{version:4.7,type:"BufferGeometry",generator:"BufferGeometry.toJSON"}};if(e.uuid=this.uuid,e.type=this.type,this.name!==""&&(e.name=this.name),Object.keys(this.userData).length>0&&(e.userData=this.userData),this.parameters!==void 0){const c=this.parameters;for(const l in c)c[l]!==void 0&&(e[l]=c[l]);return e}e.data={attributes:{}};const t=this.index;t!==null&&(e.data.index={type:t.array.constructor.name,array:Array.prototype.slice.call(t.array)});const n=this.attributes;for(const c in n){const l=n[c];e.data.attributes[c]=l.toJSON(e.data)}const s={};let r=!1;for(const c in this.morphAttributes){const l=this.morphAttributes[c],d=[];for(let u=0,h=l.length;u<h;u++){const f=l[u];d.push(f.toJSON(e.data))}d.length>0&&(s[c]=d,r=!0)}r&&(e.data.morphAttributes=s,e.data.morphTargetsRelative=this.morphTargetsRelative);const o=this.groups;o.length>0&&(e.data.groups=JSON.parse(JSON.stringify(o)));const a=this.boundingSphere;return a!==null&&(e.data.boundingSphere=a.toJSON()),e}clone(){return new this.constructor().copy(this)}copy(e){this.index=null,this.attributes={},this.morphAttributes={},this.groups=[],this.boundingBox=null,this.boundingSphere=null;const t={};this.name=e.name;const n=e.index;n!==null&&this.setIndex(n.clone());const s=e.attributes;for(const l in s){const d=s[l];this.setAttribute(l,d.clone(t))}const r=e.morphAttributes;for(const l in r){const d=[],u=r[l];for(let h=0,f=u.length;h<f;h++)d.push(u[h].clone(t));this.morphAttributes[l]=d}this.morphTargetsRelative=e.morphTargetsRelative;const o=e.groups;for(let l=0,d=o.length;l<d;l++){const u=o[l];this.addGroup(u.start,u.count,u.materialIndex)}const a=e.boundingBox;a!==null&&(this.boundingBox=a.clone());const c=e.boundingSphere;return c!==null&&(this.boundingSphere=c.clone()),this.drawRange.start=e.drawRange.start,this.drawRange.count=e.drawRange.count,this.userData=e.userData,this}dispose(){this.dispatchEvent({type:"dispose"})}}const Bl=new nt,ci=new ro,ar=new On,kl=new B,cr=new B,lr=new B,ur=new B,Xo=new B,hr=new B,zl=new B,dr=new B;class Et extends yt{constructor(e=new ht,t=new Si){super(),this.isMesh=!0,this.type="Mesh",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.count=1,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),e.morphTargetInfluences!==void 0&&(this.morphTargetInfluences=e.morphTargetInfluences.slice()),e.morphTargetDictionary!==void 0&&(this.morphTargetDictionary=Object.assign({},e.morphTargetDictionary)),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}updateMorphTargets(){const t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){const s=t[n[0]];if(s!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let r=0,o=s.length;r<o;r++){const a=s[r].name||String(r);this.morphTargetInfluences.push(0),this.morphTargetDictionary[a]=r}}}}getVertexPosition(e,t){const n=this.geometry,s=n.attributes.position,r=n.morphAttributes.position,o=n.morphTargetsRelative;t.fromBufferAttribute(s,e);const a=this.morphTargetInfluences;if(r&&a){hr.set(0,0,0);for(let c=0,l=r.length;c<l;c++){const d=a[c],u=r[c];d!==0&&(Xo.fromBufferAttribute(u,e),o?hr.addScaledVector(Xo,d):hr.addScaledVector(Xo.sub(t),d))}t.add(hr)}return t}raycast(e,t){const n=this.geometry,s=this.material,r=this.matrixWorld;s!==void 0&&(n.boundingSphere===null&&n.computeBoundingSphere(),ar.copy(n.boundingSphere),ar.applyMatrix4(r),ci.copy(e.ray).recast(e.near),!(ar.containsPoint(ci.origin)===!1&&(ci.intersectSphere(ar,kl)===null||ci.origin.distanceToSquared(kl)>(e.far-e.near)**2))&&(Bl.copy(r).invert(),ci.copy(e.ray).applyMatrix4(Bl),!(n.boundingBox!==null&&ci.intersectsBox(n.boundingBox)===!1)&&this._computeIntersections(e,t,ci)))}_computeIntersections(e,t,n){let s;const r=this.geometry,o=this.material,a=r.index,c=r.attributes.position,l=r.attributes.uv,d=r.attributes.uv1,u=r.attributes.normal,h=r.groups,f=r.drawRange;if(a!==null)if(Array.isArray(o))for(let g=0,_=h.length;g<_;g++){const m=h[g],p=o[m.materialIndex],E=Math.max(m.start,f.start),S=Math.min(a.count,Math.min(m.start+m.count,f.start+f.count));for(let y=E,A=S;y<A;y+=3){const T=a.getX(y),C=a.getX(y+1),I=a.getX(y+2);s=fr(this,p,e,n,l,d,u,T,C,I),s&&(s.faceIndex=Math.floor(y/3),s.face.materialIndex=m.materialIndex,t.push(s))}}else{const g=Math.max(0,f.start),_=Math.min(a.count,f.start+f.count);for(let m=g,p=_;m<p;m+=3){const E=a.getX(m),S=a.getX(m+1),y=a.getX(m+2);s=fr(this,o,e,n,l,d,u,E,S,y),s&&(s.faceIndex=Math.floor(m/3),t.push(s))}}else if(c!==void 0)if(Array.isArray(o))for(let g=0,_=h.length;g<_;g++){const m=h[g],p=o[m.materialIndex],E=Math.max(m.start,f.start),S=Math.min(c.count,Math.min(m.start+m.count,f.start+f.count));for(let y=E,A=S;y<A;y+=3){const T=y,C=y+1,I=y+2;s=fr(this,p,e,n,l,d,u,T,C,I),s&&(s.faceIndex=Math.floor(y/3),s.face.materialIndex=m.materialIndex,t.push(s))}}else{const g=Math.max(0,f.start),_=Math.min(c.count,f.start+f.count);for(let m=g,p=_;m<p;m+=3){const E=m,S=m+1,y=m+2;s=fr(this,o,e,n,l,d,u,E,S,y),s&&(s.faceIndex=Math.floor(m/3),t.push(s))}}}}function ug(i,e,t,n,s,r,o,a){let c;if(e.side===Bt?c=n.intersectTriangle(o,r,s,!0,a):c=n.intersectTriangle(s,r,o,e.side===ti,a),c===null)return null;dr.copy(a),dr.applyMatrix4(i.matrixWorld);const l=t.ray.origin.distanceTo(dr);return l<t.near||l>t.far?null:{distance:l,point:dr.clone(),object:i}}function fr(i,e,t,n,s,r,o,a,c,l){i.getVertexPosition(a,cr),i.getVertexPosition(c,lr),i.getVertexPosition(l,ur);const d=ug(i,e,t,n,cr,lr,ur,zl);if(d){const u=new B;tn.getBarycoord(zl,cr,lr,ur,u),s&&(d.uv=tn.getInterpolatedAttribute(s,a,c,l,u,new Ge)),r&&(d.uv1=tn.getInterpolatedAttribute(r,a,c,l,u,new Ge)),o&&(d.normal=tn.getInterpolatedAttribute(o,a,c,l,u,new B),d.normal.dot(n.direction)>0&&d.normal.multiplyScalar(-1));const h={a,b:c,c:l,normal:new B,materialIndex:0};tn.getNormal(cr,lr,ur,h.normal),d.face=h,d.barycoord=u}return d}class Xs extends ht{constructor(e=1,t=1,n=1,s=1,r=1,o=1){super(),this.type="BoxGeometry",this.parameters={width:e,height:t,depth:n,widthSegments:s,heightSegments:r,depthSegments:o};const a=this;s=Math.floor(s),r=Math.floor(r),o=Math.floor(o);const c=[],l=[],d=[],u=[];let h=0,f=0;g("z","y","x",-1,-1,n,t,e,o,r,0),g("z","y","x",1,-1,n,t,-e,o,r,1),g("x","z","y",1,1,e,n,t,s,o,2),g("x","z","y",1,-1,e,n,-t,s,o,3),g("x","y","z",1,-1,e,t,n,s,r,4),g("x","y","z",-1,-1,e,t,-n,s,r,5),this.setIndex(c),this.setAttribute("position",new dt(l,3)),this.setAttribute("normal",new dt(d,3)),this.setAttribute("uv",new dt(u,2));function g(_,m,p,E,S,y,A,T,C,I,x){const v=y/C,b=A/I,P=y/2,N=A/2,k=T/2,K=C+1,Q=I+1;let J=0,z=0;const F=new B;for(let w=0;w<Q;w++){const V=w*b-N;for(let ee=0;ee<K;ee++){const se=ee*v-P;F[_]=se*E,F[m]=V*S,F[p]=k,l.push(F.x,F.y,F.z),F[_]=0,F[m]=0,F[p]=T>0?1:-1,d.push(F.x,F.y,F.z),u.push(ee/C),u.push(1-w/I),J+=1}}for(let w=0;w<I;w++)for(let V=0;V<C;V++){const ee=h+V+K*w,se=h+V+K*(w+1),X=h+(V+1)+K*(w+1),te=h+(V+1)+K*w;c.push(ee,se,te),c.push(se,X,te),z+=6}a.addGroup(f,z,x),f+=z,h+=J}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new Xs(e.width,e.height,e.depth,e.widthSegments,e.heightSegments,e.depthSegments)}}function cs(i){const e={};for(const t in i){e[t]={};for(const n in i[t]){const s=i[t][n];s&&(s.isColor||s.isMatrix3||s.isMatrix4||s.isVector2||s.isVector3||s.isVector4||s.isTexture||s.isQuaternion)?s.isRenderTargetTexture?(console.warn("UniformsUtils: Textures of render targets cannot be cloned via cloneUniforms() or mergeUniforms()."),e[t][n]=null):e[t][n]=s.clone():Array.isArray(s)?e[t][n]=s.slice():e[t][n]=s}}return e}function Ft(i){const e={};for(let t=0;t<i.length;t++){const n=cs(i[t]);for(const s in n)e[s]=n[s]}return e}function hg(i){const e=[];for(let t=0;t<i.length;t++)e.push(i[t].clone());return e}function Yh(i){const e=i.getRenderTarget();return e===null?i.outputColorSpace:e.isXRRenderTarget===!0?e.texture.colorSpace:tt.workingColorSpace}const Oc={clone:cs,merge:Ft};var dg=`void main() {
	gl_Position = projectionMatrix * modelViewMatrix * vec4( position, 1.0 );
}`,fg=`void main() {
	gl_FragColor = vec4( 1.0, 0.0, 0.0, 1.0 );
}`;class Mn extends ii{constructor(e){super(),this.isShaderMaterial=!0,this.type="ShaderMaterial",this.defines={},this.uniforms={},this.uniformsGroups=[],this.vertexShader=dg,this.fragmentShader=fg,this.linewidth=1,this.wireframe=!1,this.wireframeLinewidth=1,this.fog=!1,this.lights=!1,this.clipping=!1,this.forceSinglePass=!0,this.extensions={clipCullDistance:!1,multiDraw:!1},this.defaultAttributeValues={color:[1,1,1],uv:[0,0],uv1:[0,0]},this.index0AttributeName=void 0,this.uniformsNeedUpdate=!1,this.glslVersion=null,e!==void 0&&this.setValues(e)}copy(e){return super.copy(e),this.fragmentShader=e.fragmentShader,this.vertexShader=e.vertexShader,this.uniforms=cs(e.uniforms),this.uniformsGroups=hg(e.uniformsGroups),this.defines=Object.assign({},e.defines),this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.fog=e.fog,this.lights=e.lights,this.clipping=e.clipping,this.extensions=Object.assign({},e.extensions),this.glslVersion=e.glslVersion,this}toJSON(e){const t=super.toJSON(e);t.glslVersion=this.glslVersion,t.uniforms={};for(const s in this.uniforms){const o=this.uniforms[s].value;o&&o.isTexture?t.uniforms[s]={type:"t",value:o.toJSON(e).uuid}:o&&o.isColor?t.uniforms[s]={type:"c",value:o.getHex()}:o&&o.isVector2?t.uniforms[s]={type:"v2",value:o.toArray()}:o&&o.isVector3?t.uniforms[s]={type:"v3",value:o.toArray()}:o&&o.isVector4?t.uniforms[s]={type:"v4",value:o.toArray()}:o&&o.isMatrix3?t.uniforms[s]={type:"m3",value:o.toArray()}:o&&o.isMatrix4?t.uniforms[s]={type:"m4",value:o.toArray()}:t.uniforms[s]={value:o}}Object.keys(this.defines).length>0&&(t.defines=this.defines),t.vertexShader=this.vertexShader,t.fragmentShader=this.fragmentShader,t.lights=this.lights,t.clipping=this.clipping;const n={};for(const s in this.extensions)this.extensions[s]===!0&&(n[s]=!0);return Object.keys(n).length>0&&(t.extensions=n),t}}class $h extends yt{constructor(){super(),this.isCamera=!0,this.type="Camera",this.matrixWorldInverse=new nt,this.projectionMatrix=new nt,this.projectionMatrixInverse=new nt,this.coordinateSystem=Dn}copy(e,t){return super.copy(e,t),this.matrixWorldInverse.copy(e.matrixWorldInverse),this.projectionMatrix.copy(e.projectionMatrix),this.projectionMatrixInverse.copy(e.projectionMatrixInverse),this.coordinateSystem=e.coordinateSystem,this}getWorldDirection(e){return super.getWorldDirection(e).negate()}updateMatrixWorld(e){super.updateMatrixWorld(e),this.matrixWorldInverse.copy(this.matrixWorld).invert()}updateWorldMatrix(e,t){super.updateWorldMatrix(e,t),this.matrixWorldInverse.copy(this.matrixWorld).invert()}clone(){return new this.constructor().copy(this)}}const Wn=new B,Hl=new Ge,Gl=new Ge;class Qt extends $h{constructor(e=50,t=1,n=.1,s=2e3){super(),this.isPerspectiveCamera=!0,this.type="PerspectiveCamera",this.fov=e,this.zoom=1,this.near=n,this.far=s,this.focus=10,this.aspect=t,this.view=null,this.filmGauge=35,this.filmOffset=0,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.fov=e.fov,this.zoom=e.zoom,this.near=e.near,this.far=e.far,this.focus=e.focus,this.aspect=e.aspect,this.view=e.view===null?null:Object.assign({},e.view),this.filmGauge=e.filmGauge,this.filmOffset=e.filmOffset,this}setFocalLength(e){const t=.5*this.getFilmHeight()/e;this.fov=Hs*2*Math.atan(t),this.updateProjectionMatrix()}getFocalLength(){const e=Math.tan(Ls*.5*this.fov);return .5*this.getFilmHeight()/e}getEffectiveFOV(){return Hs*2*Math.atan(Math.tan(Ls*.5*this.fov)/this.zoom)}getFilmWidth(){return this.filmGauge*Math.min(this.aspect,1)}getFilmHeight(){return this.filmGauge/Math.max(this.aspect,1)}getViewBounds(e,t,n){Wn.set(-1,-1,.5).applyMatrix4(this.projectionMatrixInverse),t.set(Wn.x,Wn.y).multiplyScalar(-e/Wn.z),Wn.set(1,1,.5).applyMatrix4(this.projectionMatrixInverse),n.set(Wn.x,Wn.y).multiplyScalar(-e/Wn.z)}getViewSize(e,t){return this.getViewBounds(e,Hl,Gl),t.subVectors(Gl,Hl)}setViewOffset(e,t,n,s,r,o){this.aspect=e/t,this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=s,this.view.width=r,this.view.height=o,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){const e=this.near;let t=e*Math.tan(Ls*.5*this.fov)/this.zoom,n=2*t,s=this.aspect*n,r=-.5*s;const o=this.view;if(this.view!==null&&this.view.enabled){const c=o.fullWidth,l=o.fullHeight;r+=o.offsetX*s/c,t-=o.offsetY*n/l,s*=o.width/c,n*=o.height/l}const a=this.filmOffset;a!==0&&(r+=e*a/this.getFilmWidth()),this.projectionMatrix.makePerspective(r,r+s,t,t-n,e,this.far,this.coordinateSystem),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){const t=super.toJSON(e);return t.object.fov=this.fov,t.object.zoom=this.zoom,t.object.near=this.near,t.object.far=this.far,t.object.focus=this.focus,t.object.aspect=this.aspect,this.view!==null&&(t.object.view=Object.assign({},this.view)),t.object.filmGauge=this.filmGauge,t.object.filmOffset=this.filmOffset,t}}const Bi=-90,ki=1;class pg extends yt{constructor(e,t,n){super(),this.type="CubeCamera",this.renderTarget=n,this.coordinateSystem=null,this.activeMipmapLevel=0;const s=new Qt(Bi,ki,e,t);s.layers=this.layers,this.add(s);const r=new Qt(Bi,ki,e,t);r.layers=this.layers,this.add(r);const o=new Qt(Bi,ki,e,t);o.layers=this.layers,this.add(o);const a=new Qt(Bi,ki,e,t);a.layers=this.layers,this.add(a);const c=new Qt(Bi,ki,e,t);c.layers=this.layers,this.add(c);const l=new Qt(Bi,ki,e,t);l.layers=this.layers,this.add(l)}updateCoordinateSystem(){const e=this.coordinateSystem,t=this.children.concat(),[n,s,r,o,a,c]=t;for(const l of t)this.remove(l);if(e===Dn)n.up.set(0,1,0),n.lookAt(1,0,0),s.up.set(0,1,0),s.lookAt(-1,0,0),r.up.set(0,0,-1),r.lookAt(0,1,0),o.up.set(0,0,1),o.lookAt(0,-1,0),a.up.set(0,1,0),a.lookAt(0,0,1),c.up.set(0,1,0),c.lookAt(0,0,-1);else if(e===$r)n.up.set(0,-1,0),n.lookAt(-1,0,0),s.up.set(0,-1,0),s.lookAt(1,0,0),r.up.set(0,0,1),r.lookAt(0,1,0),o.up.set(0,0,-1),o.lookAt(0,-1,0),a.up.set(0,-1,0),a.lookAt(0,0,1),c.up.set(0,-1,0),c.lookAt(0,0,-1);else throw new Error("THREE.CubeCamera.updateCoordinateSystem(): Invalid coordinate system: "+e);for(const l of t)this.add(l),l.updateMatrixWorld()}update(e,t){this.parent===null&&this.updateMatrixWorld();const{renderTarget:n,activeMipmapLevel:s}=this;this.coordinateSystem!==e.coordinateSystem&&(this.coordinateSystem=e.coordinateSystem,this.updateCoordinateSystem());const[r,o,a,c,l,d]=this.children,u=e.getRenderTarget(),h=e.getActiveCubeFace(),f=e.getActiveMipmapLevel(),g=e.xr.enabled;e.xr.enabled=!1;const _=n.texture.generateMipmaps;n.texture.generateMipmaps=!1,e.setRenderTarget(n,0,s),e.render(t,r),e.setRenderTarget(n,1,s),e.render(t,o),e.setRenderTarget(n,2,s),e.render(t,a),e.setRenderTarget(n,3,s),e.render(t,c),e.setRenderTarget(n,4,s),e.render(t,l),n.texture.generateMipmaps=_,e.setRenderTarget(n,5,s),e.render(t,d),e.setRenderTarget(u,h,f),e.xr.enabled=g,n.texture.needsPMREMUpdate=!0}}class jh extends Dt{constructor(e=[],t=ss,n,s,r,o,a,c,l,d){super(e,t,n,s,r,o,a,c,l,d),this.isCubeTexture=!0,this.flipY=!1}get images(){return this.image}set images(e){this.image=e}}class mg extends Ei{constructor(e=1,t={}){super(e,e,t),this.isWebGLCubeRenderTarget=!0;const n={width:e,height:e,depth:1},s=[n,n,n,n,n,n];this.texture=new jh(s),this._setTextureOptions(t),this.texture.isRenderTargetTexture=!0}fromEquirectangularTexture(e,t){this.texture.type=t.type,this.texture.colorSpace=t.colorSpace,this.texture.generateMipmaps=t.generateMipmaps,this.texture.minFilter=t.minFilter,this.texture.magFilter=t.magFilter;const n={uniforms:{tEquirect:{value:null}},vertexShader:`

				varying vec3 vWorldDirection;

				vec3 transformDirection( in vec3 dir, in mat4 matrix ) {

					return normalize( ( matrix * vec4( dir, 0.0 ) ).xyz );

				}

				void main() {

					vWorldDirection = transformDirection( position, modelMatrix );

					#include <begin_vertex>
					#include <project_vertex>

				}
			`,fragmentShader:`

				uniform sampler2D tEquirect;

				varying vec3 vWorldDirection;

				#include <common>

				void main() {

					vec3 direction = normalize( vWorldDirection );

					vec2 sampleUV = equirectUv( direction );

					gl_FragColor = texture2D( tEquirect, sampleUV );

				}
			`},s=new Xs(5,5,5),r=new Mn({name:"CubemapFromEquirect",uniforms:cs(n.uniforms),vertexShader:n.vertexShader,fragmentShader:n.fragmentShader,side:Bt,blending:Kn});r.uniforms.tEquirect.value=t;const o=new Et(s,r),a=t.minFilter;return t.minFilter===_i&&(t.minFilter=gn),new pg(1,10,this).update(e,o),t.minFilter=a,o.geometry.dispose(),o.material.dispose(),this}clear(e,t=!0,n=!0,s=!0){const r=e.getRenderTarget();for(let o=0;o<6;o++)e.setRenderTarget(this,o),e.clear(t,n,s);e.setRenderTarget(r)}}class yi extends yt{constructor(){super(),this.isGroup=!0,this.type="Group"}}const gg={type:"move"};class qo{constructor(){this._targetRay=null,this._grip=null,this._hand=null}getHandSpace(){return this._hand===null&&(this._hand=new yi,this._hand.matrixAutoUpdate=!1,this._hand.visible=!1,this._hand.joints={},this._hand.inputState={pinching:!1}),this._hand}getTargetRaySpace(){return this._targetRay===null&&(this._targetRay=new yi,this._targetRay.matrixAutoUpdate=!1,this._targetRay.visible=!1,this._targetRay.hasLinearVelocity=!1,this._targetRay.linearVelocity=new B,this._targetRay.hasAngularVelocity=!1,this._targetRay.angularVelocity=new B),this._targetRay}getGripSpace(){return this._grip===null&&(this._grip=new yi,this._grip.matrixAutoUpdate=!1,this._grip.visible=!1,this._grip.hasLinearVelocity=!1,this._grip.linearVelocity=new B,this._grip.hasAngularVelocity=!1,this._grip.angularVelocity=new B),this._grip}dispatchEvent(e){return this._targetRay!==null&&this._targetRay.dispatchEvent(e),this._grip!==null&&this._grip.dispatchEvent(e),this._hand!==null&&this._hand.dispatchEvent(e),this}connect(e){if(e&&e.hand){const t=this._hand;if(t)for(const n of e.hand.values())this._getHandJoint(t,n)}return this.dispatchEvent({type:"connected",data:e}),this}disconnect(e){return this.dispatchEvent({type:"disconnected",data:e}),this._targetRay!==null&&(this._targetRay.visible=!1),this._grip!==null&&(this._grip.visible=!1),this._hand!==null&&(this._hand.visible=!1),this}update(e,t,n){let s=null,r=null,o=null;const a=this._targetRay,c=this._grip,l=this._hand;if(e&&t.session.visibilityState!=="visible-blurred"){if(l&&e.hand){o=!0;for(const _ of e.hand.values()){const m=t.getJointPose(_,n),p=this._getHandJoint(l,_);m!==null&&(p.matrix.fromArray(m.transform.matrix),p.matrix.decompose(p.position,p.rotation,p.scale),p.matrixWorldNeedsUpdate=!0,p.jointRadius=m.radius),p.visible=m!==null}const d=l.joints["index-finger-tip"],u=l.joints["thumb-tip"],h=d.position.distanceTo(u.position),f=.02,g=.005;l.inputState.pinching&&h>f+g?(l.inputState.pinching=!1,this.dispatchEvent({type:"pinchend",handedness:e.handedness,target:this})):!l.inputState.pinching&&h<=f-g&&(l.inputState.pinching=!0,this.dispatchEvent({type:"pinchstart",handedness:e.handedness,target:this}))}else c!==null&&e.gripSpace&&(r=t.getPose(e.gripSpace,n),r!==null&&(c.matrix.fromArray(r.transform.matrix),c.matrix.decompose(c.position,c.rotation,c.scale),c.matrixWorldNeedsUpdate=!0,r.linearVelocity?(c.hasLinearVelocity=!0,c.linearVelocity.copy(r.linearVelocity)):c.hasLinearVelocity=!1,r.angularVelocity?(c.hasAngularVelocity=!0,c.angularVelocity.copy(r.angularVelocity)):c.hasAngularVelocity=!1));a!==null&&(s=t.getPose(e.targetRaySpace,n),s===null&&r!==null&&(s=r),s!==null&&(a.matrix.fromArray(s.transform.matrix),a.matrix.decompose(a.position,a.rotation,a.scale),a.matrixWorldNeedsUpdate=!0,s.linearVelocity?(a.hasLinearVelocity=!0,a.linearVelocity.copy(s.linearVelocity)):a.hasLinearVelocity=!1,s.angularVelocity?(a.hasAngularVelocity=!0,a.angularVelocity.copy(s.angularVelocity)):a.hasAngularVelocity=!1,this.dispatchEvent(gg)))}return a!==null&&(a.visible=s!==null),c!==null&&(c.visible=r!==null),l!==null&&(l.visible=o!==null),this}_getHandJoint(e,t){if(e.joints[t.jointName]===void 0){const n=new yi;n.matrixAutoUpdate=!1,n.visible=!1,e.joints[t.jointName]=n,e.add(n)}return e.joints[t.jointName]}}class Zh extends yt{constructor(){super(),this.isScene=!0,this.type="Scene",this.background=null,this.environment=null,this.fog=null,this.backgroundBlurriness=0,this.backgroundIntensity=1,this.backgroundRotation=new Sn,this.environmentIntensity=1,this.environmentRotation=new Sn,this.overrideMaterial=null,typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}copy(e,t){return super.copy(e,t),e.background!==null&&(this.background=e.background.clone()),e.environment!==null&&(this.environment=e.environment.clone()),e.fog!==null&&(this.fog=e.fog.clone()),this.backgroundBlurriness=e.backgroundBlurriness,this.backgroundIntensity=e.backgroundIntensity,this.backgroundRotation.copy(e.backgroundRotation),this.environmentIntensity=e.environmentIntensity,this.environmentRotation.copy(e.environmentRotation),e.overrideMaterial!==null&&(this.overrideMaterial=e.overrideMaterial.clone()),this.matrixAutoUpdate=e.matrixAutoUpdate,this}toJSON(e){const t=super.toJSON(e);return this.fog!==null&&(t.object.fog=this.fog.toJSON()),this.backgroundBlurriness>0&&(t.object.backgroundBlurriness=this.backgroundBlurriness),this.backgroundIntensity!==1&&(t.object.backgroundIntensity=this.backgroundIntensity),t.object.backgroundRotation=this.backgroundRotation.toArray(),this.environmentIntensity!==1&&(t.object.environmentIntensity=this.environmentIntensity),t.object.environmentRotation=this.environmentRotation.toArray(),t}}class Kh{constructor(e,t){this.isInterleavedBuffer=!0,this.array=e,this.stride=t,this.count=e!==void 0?e.length/t:0,this.usage=fc,this.updateRanges=[],this.version=0,this.uuid=Un()}onUploadCallback(){}set needsUpdate(e){e===!0&&this.version++}setUsage(e){return this.usage=e,this}addUpdateRange(e,t){this.updateRanges.push({start:e,count:t})}clearUpdateRanges(){this.updateRanges.length=0}copy(e){return this.array=new e.array.constructor(e.array),this.count=e.count,this.stride=e.stride,this.usage=e.usage,this}copyAt(e,t,n){e*=this.stride,n*=t.stride;for(let s=0,r=this.stride;s<r;s++)this.array[e+s]=t.array[n+s];return this}set(e,t=0){return this.array.set(e,t),this}clone(e){e.arrayBuffers===void 0&&(e.arrayBuffers={}),this.array.buffer._uuid===void 0&&(this.array.buffer._uuid=Un()),e.arrayBuffers[this.array.buffer._uuid]===void 0&&(e.arrayBuffers[this.array.buffer._uuid]=this.array.slice(0).buffer);const t=new this.array.constructor(e.arrayBuffers[this.array.buffer._uuid]),n=new this.constructor(t,this.stride);return n.setUsage(this.usage),n}onUpload(e){return this.onUploadCallback=e,this}toJSON(e){return e.arrayBuffers===void 0&&(e.arrayBuffers={}),this.array.buffer._uuid===void 0&&(this.array.buffer._uuid=Un()),e.arrayBuffers[this.array.buffer._uuid]===void 0&&(e.arrayBuffers[this.array.buffer._uuid]=Array.from(new Uint32Array(this.array.buffer))),{uuid:this.uuid,buffer:this.array.buffer._uuid,type:this.array.constructor.name,stride:this.stride}}}const Ut=new B;class Wt{constructor(e,t,n,s=!1){this.isInterleavedBufferAttribute=!0,this.name="",this.data=e,this.itemSize=t,this.offset=n,this.normalized=s}get count(){return this.data.count}get array(){return this.data.array}set needsUpdate(e){this.data.needsUpdate=e}applyMatrix4(e){for(let t=0,n=this.data.count;t<n;t++)Ut.fromBufferAttribute(this,t),Ut.applyMatrix4(e),this.setXYZ(t,Ut.x,Ut.y,Ut.z);return this}applyNormalMatrix(e){for(let t=0,n=this.count;t<n;t++)Ut.fromBufferAttribute(this,t),Ut.applyNormalMatrix(e),this.setXYZ(t,Ut.x,Ut.y,Ut.z);return this}transformDirection(e){for(let t=0,n=this.count;t<n;t++)Ut.fromBufferAttribute(this,t),Ut.transformDirection(e),this.setXYZ(t,Ut.x,Ut.y,Ut.z);return this}getComponent(e,t){let n=this.array[e*this.data.stride+this.offset+t];return this.normalized&&(n=un(n,this.array)),n}setComponent(e,t,n){return this.normalized&&(n=ot(n,this.array)),this.data.array[e*this.data.stride+this.offset+t]=n,this}setX(e,t){return this.normalized&&(t=ot(t,this.array)),this.data.array[e*this.data.stride+this.offset]=t,this}setY(e,t){return this.normalized&&(t=ot(t,this.array)),this.data.array[e*this.data.stride+this.offset+1]=t,this}setZ(e,t){return this.normalized&&(t=ot(t,this.array)),this.data.array[e*this.data.stride+this.offset+2]=t,this}setW(e,t){return this.normalized&&(t=ot(t,this.array)),this.data.array[e*this.data.stride+this.offset+3]=t,this}getX(e){let t=this.data.array[e*this.data.stride+this.offset];return this.normalized&&(t=un(t,this.array)),t}getY(e){let t=this.data.array[e*this.data.stride+this.offset+1];return this.normalized&&(t=un(t,this.array)),t}getZ(e){let t=this.data.array[e*this.data.stride+this.offset+2];return this.normalized&&(t=un(t,this.array)),t}getW(e){let t=this.data.array[e*this.data.stride+this.offset+3];return this.normalized&&(t=un(t,this.array)),t}setXY(e,t,n){return e=e*this.data.stride+this.offset,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array)),this.data.array[e+0]=t,this.data.array[e+1]=n,this}setXYZ(e,t,n,s){return e=e*this.data.stride+this.offset,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array),s=ot(s,this.array)),this.data.array[e+0]=t,this.data.array[e+1]=n,this.data.array[e+2]=s,this}setXYZW(e,t,n,s,r){return e=e*this.data.stride+this.offset,this.normalized&&(t=ot(t,this.array),n=ot(n,this.array),s=ot(s,this.array),r=ot(r,this.array)),this.data.array[e+0]=t,this.data.array[e+1]=n,this.data.array[e+2]=s,this.data.array[e+3]=r,this}clone(e){if(e===void 0){console.log("THREE.InterleavedBufferAttribute.clone(): Cloning an interleaved buffer attribute will de-interleave buffer data.");const t=[];for(let n=0;n<this.count;n++){const s=n*this.data.stride+this.offset;for(let r=0;r<this.itemSize;r++)t.push(this.data.array[s+r])}return new gt(new this.array.constructor(t),this.itemSize,this.normalized)}else return e.interleavedBuffers===void 0&&(e.interleavedBuffers={}),e.interleavedBuffers[this.data.uuid]===void 0&&(e.interleavedBuffers[this.data.uuid]=this.data.clone(e)),new Wt(e.interleavedBuffers[this.data.uuid],this.itemSize,this.offset,this.normalized)}toJSON(e){if(e===void 0){console.log("THREE.InterleavedBufferAttribute.toJSON(): Serializing an interleaved buffer attribute will de-interleave buffer data.");const t=[];for(let n=0;n<this.count;n++){const s=n*this.data.stride+this.offset;for(let r=0;r<this.itemSize;r++)t.push(this.data.array[s+r])}return{itemSize:this.itemSize,type:this.array.constructor.name,array:t,normalized:this.normalized}}else return e.interleavedBuffers===void 0&&(e.interleavedBuffers={}),e.interleavedBuffers[this.data.uuid]===void 0&&(e.interleavedBuffers[this.data.uuid]=this.data.toJSON(e)),{isInterleavedBufferAttribute:!0,itemSize:this.itemSize,data:this.data.uuid,offset:this.offset,normalized:this.normalized}}}class Jh extends ii{constructor(e){super(),this.isSpriteMaterial=!0,this.type="SpriteMaterial",this.color=new Oe(16777215),this.map=null,this.alphaMap=null,this.rotation=0,this.sizeAttenuation=!0,this.transparent=!0,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.alphaMap=e.alphaMap,this.rotation=e.rotation,this.sizeAttenuation=e.sizeAttenuation,this.fog=e.fog,this}}let zi;const vs=new B,Hi=new B,Gi=new B,Vi=new Ge,xs=new Ge,Qh=new nt,pr=new B,Ss=new B,mr=new B,Vl=new Ge,Yo=new Ge,Wl=new Ge;class _g extends yt{constructor(e=new Jh){if(super(),this.isSprite=!0,this.type="Sprite",zi===void 0){zi=new ht;const t=new Float32Array([-.5,-.5,0,0,0,.5,-.5,0,1,0,.5,.5,0,1,1,-.5,.5,0,0,1]),n=new Kh(t,5);zi.setIndex([0,1,2,0,2,3]),zi.setAttribute("position",new Wt(n,3,0,!1)),zi.setAttribute("uv",new Wt(n,2,3,!1))}this.geometry=zi,this.material=e,this.center=new Ge(.5,.5),this.count=1}raycast(e,t){e.camera===null&&console.error('THREE.Sprite: "Raycaster.camera" needs to be set in order to raycast against sprites.'),Hi.setFromMatrixScale(this.matrixWorld),Qh.copy(e.camera.matrixWorld),this.modelViewMatrix.multiplyMatrices(e.camera.matrixWorldInverse,this.matrixWorld),Gi.setFromMatrixPosition(this.modelViewMatrix),e.camera.isPerspectiveCamera&&this.material.sizeAttenuation===!1&&Hi.multiplyScalar(-Gi.z);const n=this.material.rotation;let s,r;n!==0&&(r=Math.cos(n),s=Math.sin(n));const o=this.center;gr(pr.set(-.5,-.5,0),Gi,o,Hi,s,r),gr(Ss.set(.5,-.5,0),Gi,o,Hi,s,r),gr(mr.set(.5,.5,0),Gi,o,Hi,s,r),Vl.set(0,0),Yo.set(1,0),Wl.set(1,1);let a=e.ray.intersectTriangle(pr,Ss,mr,!1,vs);if(a===null&&(gr(Ss.set(-.5,.5,0),Gi,o,Hi,s,r),Yo.set(0,1),a=e.ray.intersectTriangle(pr,mr,Ss,!1,vs),a===null))return;const c=e.ray.origin.distanceTo(vs);c<e.near||c>e.far||t.push({distance:c,point:vs.clone(),uv:tn.getInterpolation(vs,pr,Ss,mr,Vl,Yo,Wl,new Ge),face:null,object:this})}copy(e,t){return super.copy(e,t),e.center!==void 0&&this.center.copy(e.center),this.material=e.material,this}}function gr(i,e,t,n,s,r){Vi.subVectors(i,t).addScalar(.5).multiply(n),s!==void 0?(xs.x=r*Vi.x-s*Vi.y,xs.y=s*Vi.x+r*Vi.y):xs.copy(Vi),i.copy(e),i.x+=xs.x,i.y+=xs.y,i.applyMatrix4(Qh)}class yg extends Dt{constructor(e=null,t=1,n=1,s,r,o,a,c,l=jt,d=jt,u,h){super(null,o,a,c,l,d,s,r,u,h),this.isDataTexture=!0,this.image={data:e,width:t,height:n},this.generateMipmaps=!1,this.flipY=!1,this.unpackAlignment=1}}class pc extends gt{constructor(e,t,n,s=1){super(e,t,n),this.isInstancedBufferAttribute=!0,this.meshPerAttribute=s}copy(e){return super.copy(e),this.meshPerAttribute=e.meshPerAttribute,this}toJSON(){const e=super.toJSON();return e.meshPerAttribute=this.meshPerAttribute,e.isInstancedBufferAttribute=!0,e}}const Wi=new nt,Xl=new nt,_r=[],ql=new bn,vg=new nt,Ms=new Et,bs=new On;class xg extends Et{constructor(e,t,n){super(e,t),this.isInstancedMesh=!0,this.instanceMatrix=new pc(new Float32Array(n*16),16),this.instanceColor=null,this.morphTexture=null,this.count=n,this.boundingBox=null,this.boundingSphere=null;for(let s=0;s<n;s++)this.setMatrixAt(s,vg)}computeBoundingBox(){const e=this.geometry,t=this.count;this.boundingBox===null&&(this.boundingBox=new bn),e.boundingBox===null&&e.computeBoundingBox(),this.boundingBox.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Wi),ql.copy(e.boundingBox).applyMatrix4(Wi),this.boundingBox.union(ql)}computeBoundingSphere(){const e=this.geometry,t=this.count;this.boundingSphere===null&&(this.boundingSphere=new On),e.boundingSphere===null&&e.computeBoundingSphere(),this.boundingSphere.makeEmpty();for(let n=0;n<t;n++)this.getMatrixAt(n,Wi),bs.copy(e.boundingSphere).applyMatrix4(Wi),this.boundingSphere.union(bs)}copy(e,t){return super.copy(e,t),this.instanceMatrix.copy(e.instanceMatrix),e.morphTexture!==null&&(this.morphTexture=e.morphTexture.clone()),e.instanceColor!==null&&(this.instanceColor=e.instanceColor.clone()),this.count=e.count,e.boundingBox!==null&&(this.boundingBox=e.boundingBox.clone()),e.boundingSphere!==null&&(this.boundingSphere=e.boundingSphere.clone()),this}getColorAt(e,t){t.fromArray(this.instanceColor.array,e*3)}getMatrixAt(e,t){t.fromArray(this.instanceMatrix.array,e*16)}getMorphAt(e,t){const n=t.morphTargetInfluences,s=this.morphTexture.source.data.data,r=n.length+1,o=e*r+1;for(let a=0;a<n.length;a++)n[a]=s[o+a]}raycast(e,t){const n=this.matrixWorld,s=this.count;if(Ms.geometry=this.geometry,Ms.material=this.material,Ms.material!==void 0&&(this.boundingSphere===null&&this.computeBoundingSphere(),bs.copy(this.boundingSphere),bs.applyMatrix4(n),e.ray.intersectsSphere(bs)!==!1))for(let r=0;r<s;r++){this.getMatrixAt(r,Wi),Xl.multiplyMatrices(n,Wi),Ms.matrixWorld=Xl,Ms.raycast(e,_r);for(let o=0,a=_r.length;o<a;o++){const c=_r[o];c.instanceId=r,c.object=this,t.push(c)}_r.length=0}}setColorAt(e,t){this.instanceColor===null&&(this.instanceColor=new pc(new Float32Array(this.instanceMatrix.count*3).fill(1),3)),t.toArray(this.instanceColor.array,e*3)}setMatrixAt(e,t){t.toArray(this.instanceMatrix.array,e*16)}setMorphAt(e,t){const n=t.morphTargetInfluences,s=n.length+1;this.morphTexture===null&&(this.morphTexture=new yg(new Float32Array(s*this.count),s,this.count,Pc,_n));const r=this.morphTexture.source.data.data;let o=0;for(let l=0;l<n.length;l++)o+=n[l];const a=this.geometry.morphTargetsRelative?1:1-o,c=s*e;r[c]=a,r.set(n,c+1)}updateMorphTargets(){}dispose(){this.dispatchEvent({type:"dispose"}),this.morphTexture!==null&&(this.morphTexture.dispose(),this.morphTexture=null)}}const $o=new B,Sg=new B,Mg=new Ve;class Xn{constructor(e=new B(1,0,0),t=0){this.isPlane=!0,this.normal=e,this.constant=t}set(e,t){return this.normal.copy(e),this.constant=t,this}setComponents(e,t,n,s){return this.normal.set(e,t,n),this.constant=s,this}setFromNormalAndCoplanarPoint(e,t){return this.normal.copy(e),this.constant=-t.dot(this.normal),this}setFromCoplanarPoints(e,t,n){const s=$o.subVectors(n,t).cross(Sg.subVectors(e,t)).normalize();return this.setFromNormalAndCoplanarPoint(s,e),this}copy(e){return this.normal.copy(e.normal),this.constant=e.constant,this}normalize(){const e=1/this.normal.length();return this.normal.multiplyScalar(e),this.constant*=e,this}negate(){return this.constant*=-1,this.normal.negate(),this}distanceToPoint(e){return this.normal.dot(e)+this.constant}distanceToSphere(e){return this.distanceToPoint(e.center)-e.radius}projectPoint(e,t){return t.copy(e).addScaledVector(this.normal,-this.distanceToPoint(e))}intersectLine(e,t){const n=e.delta($o),s=this.normal.dot(n);if(s===0)return this.distanceToPoint(e.start)===0?t.copy(e.start):null;const r=-(e.start.dot(this.normal)+this.constant)/s;return r<0||r>1?null:t.copy(e.start).addScaledVector(n,r)}intersectsLine(e){const t=this.distanceToPoint(e.start),n=this.distanceToPoint(e.end);return t<0&&n>0||n<0&&t>0}intersectsBox(e){return e.intersectsPlane(this)}intersectsSphere(e){return e.intersectsPlane(this)}coplanarPoint(e){return e.copy(this.normal).multiplyScalar(-this.constant)}applyMatrix4(e,t){const n=t||Mg.getNormalMatrix(e),s=this.coplanarPoint($o).applyMatrix4(e),r=this.normal.applyMatrix3(n).normalize();return this.constant=-s.dot(r),this}translate(e){return this.constant-=e.dot(this.normal),this}equals(e){return e.normal.equals(this.normal)&&e.constant===this.constant}clone(){return new this.constructor().copy(this)}}const li=new On,yr=new B;class Bc{constructor(e=new Xn,t=new Xn,n=new Xn,s=new Xn,r=new Xn,o=new Xn){this.planes=[e,t,n,s,r,o]}set(e,t,n,s,r,o){const a=this.planes;return a[0].copy(e),a[1].copy(t),a[2].copy(n),a[3].copy(s),a[4].copy(r),a[5].copy(o),this}copy(e){const t=this.planes;for(let n=0;n<6;n++)t[n].copy(e.planes[n]);return this}setFromProjectionMatrix(e,t=Dn){const n=this.planes,s=e.elements,r=s[0],o=s[1],a=s[2],c=s[3],l=s[4],d=s[5],u=s[6],h=s[7],f=s[8],g=s[9],_=s[10],m=s[11],p=s[12],E=s[13],S=s[14],y=s[15];if(n[0].setComponents(c-r,h-l,m-f,y-p).normalize(),n[1].setComponents(c+r,h+l,m+f,y+p).normalize(),n[2].setComponents(c+o,h+d,m+g,y+E).normalize(),n[3].setComponents(c-o,h-d,m-g,y-E).normalize(),n[4].setComponents(c-a,h-u,m-_,y-S).normalize(),t===Dn)n[5].setComponents(c+a,h+u,m+_,y+S).normalize();else if(t===$r)n[5].setComponents(a,u,_,S).normalize();else throw new Error("THREE.Frustum.setFromProjectionMatrix(): Invalid coordinate system: "+t);return this}intersectsObject(e){if(e.boundingSphere!==void 0)e.boundingSphere===null&&e.computeBoundingSphere(),li.copy(e.boundingSphere).applyMatrix4(e.matrixWorld);else{const t=e.geometry;t.boundingSphere===null&&t.computeBoundingSphere(),li.copy(t.boundingSphere).applyMatrix4(e.matrixWorld)}return this.intersectsSphere(li)}intersectsSprite(e){return li.center.set(0,0,0),li.radius=.7071067811865476,li.applyMatrix4(e.matrixWorld),this.intersectsSphere(li)}intersectsSphere(e){const t=this.planes,n=e.center,s=-e.radius;for(let r=0;r<6;r++)if(t[r].distanceToPoint(n)<s)return!1;return!0}intersectsBox(e){const t=this.planes;for(let n=0;n<6;n++){const s=t[n];if(yr.x=s.normal.x>0?e.max.x:e.min.x,yr.y=s.normal.y>0?e.max.y:e.min.y,yr.z=s.normal.z>0?e.max.z:e.min.z,s.distanceToPoint(yr)<0)return!1}return!0}containsPoint(e){const t=this.planes;for(let n=0;n<6;n++)if(t[n].distanceToPoint(e)<0)return!1;return!0}clone(){return new this.constructor().copy(this)}}class Rs extends ii{constructor(e){super(),this.isLineBasicMaterial=!0,this.type="LineBasicMaterial",this.color=new Oe(16777215),this.map=null,this.linewidth=1,this.linecap="round",this.linejoin="round",this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.linewidth=e.linewidth,this.linecap=e.linecap,this.linejoin=e.linejoin,this.fog=e.fog,this}}const Zr=new B,Kr=new B,Yl=new nt,Es=new ro,vr=new On,jo=new B,$l=new B;class ed extends yt{constructor(e=new ht,t=new Rs){super(),this.isLine=!0,this.type="Line",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}computeLineDistances(){const e=this.geometry;if(e.index===null){const t=e.attributes.position,n=[0];for(let s=1,r=t.count;s<r;s++)Zr.fromBufferAttribute(t,s-1),Kr.fromBufferAttribute(t,s),n[s]=n[s-1],n[s]+=Zr.distanceTo(Kr);e.setAttribute("lineDistance",new dt(n,1))}else console.warn("THREE.Line.computeLineDistances(): Computation only possible with non-indexed BufferGeometry.");return this}raycast(e,t){const n=this.geometry,s=this.matrixWorld,r=e.params.Line.threshold,o=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),vr.copy(n.boundingSphere),vr.applyMatrix4(s),vr.radius+=r,e.ray.intersectsSphere(vr)===!1)return;Yl.copy(s).invert(),Es.copy(e.ray).applyMatrix4(Yl);const a=r/((this.scale.x+this.scale.y+this.scale.z)/3),c=a*a,l=this.isLineSegments?2:1,d=n.index,h=n.attributes.position;if(d!==null){const f=Math.max(0,o.start),g=Math.min(d.count,o.start+o.count);for(let _=f,m=g-1;_<m;_+=l){const p=d.getX(_),E=d.getX(_+1),S=xr(this,e,Es,c,p,E,_);S&&t.push(S)}if(this.isLineLoop){const _=d.getX(g-1),m=d.getX(f),p=xr(this,e,Es,c,_,m,g-1);p&&t.push(p)}}else{const f=Math.max(0,o.start),g=Math.min(h.count,o.start+o.count);for(let _=f,m=g-1;_<m;_+=l){const p=xr(this,e,Es,c,_,_+1,_);p&&t.push(p)}if(this.isLineLoop){const _=xr(this,e,Es,c,g-1,f,g-1);_&&t.push(_)}}}updateMorphTargets(){const t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){const s=t[n[0]];if(s!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let r=0,o=s.length;r<o;r++){const a=s[r].name||String(r);this.morphTargetInfluences.push(0),this.morphTargetDictionary[a]=r}}}}}function xr(i,e,t,n,s,r,o){const a=i.geometry.attributes.position;if(Zr.fromBufferAttribute(a,s),Kr.fromBufferAttribute(a,r),t.distanceSqToSegment(Zr,Kr,jo,$l)>n)return;jo.applyMatrix4(i.matrixWorld);const l=e.ray.origin.distanceTo(jo);if(!(l<e.near||l>e.far))return{distance:l,point:$l.clone().applyMatrix4(i.matrixWorld),index:o,face:null,faceIndex:null,barycoord:null,object:i}}const jl=new B,Zl=new B;class Zo extends ed{constructor(e,t){super(e,t),this.isLineSegments=!0,this.type="LineSegments"}computeLineDistances(){const e=this.geometry;if(e.index===null){const t=e.attributes.position,n=[];for(let s=0,r=t.count;s<r;s+=2)jl.fromBufferAttribute(t,s),Zl.fromBufferAttribute(t,s+1),n[s]=s===0?0:n[s-1],n[s+1]=n[s]+jl.distanceTo(Zl);e.setAttribute("lineDistance",new dt(n,1))}else console.warn("THREE.LineSegments.computeLineDistances(): Computation only possible with non-indexed BufferGeometry.");return this}}class kr extends ii{constructor(e){super(),this.isPointsMaterial=!0,this.type="PointsMaterial",this.color=new Oe(16777215),this.map=null,this.alphaMap=null,this.size=1,this.sizeAttenuation=!0,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.color.copy(e.color),this.map=e.map,this.alphaMap=e.alphaMap,this.size=e.size,this.sizeAttenuation=e.sizeAttenuation,this.fog=e.fog,this}}const Kl=new nt,mc=new ro,Sr=new On,Mr=new B;class zr extends yt{constructor(e=new ht,t=new kr){super(),this.isPoints=!0,this.type="Points",this.geometry=e,this.material=t,this.morphTargetDictionary=void 0,this.morphTargetInfluences=void 0,this.updateMorphTargets()}copy(e,t){return super.copy(e,t),this.material=Array.isArray(e.material)?e.material.slice():e.material,this.geometry=e.geometry,this}raycast(e,t){const n=this.geometry,s=this.matrixWorld,r=e.params.Points.threshold,o=n.drawRange;if(n.boundingSphere===null&&n.computeBoundingSphere(),Sr.copy(n.boundingSphere),Sr.applyMatrix4(s),Sr.radius+=r,e.ray.intersectsSphere(Sr)===!1)return;Kl.copy(s).invert(),mc.copy(e.ray).applyMatrix4(Kl);const a=r/((this.scale.x+this.scale.y+this.scale.z)/3),c=a*a,l=n.index,u=n.attributes.position;if(l!==null){const h=Math.max(0,o.start),f=Math.min(l.count,o.start+o.count);for(let g=h,_=f;g<_;g++){const m=l.getX(g);Mr.fromBufferAttribute(u,m),Jl(Mr,m,c,s,e,t,this)}}else{const h=Math.max(0,o.start),f=Math.min(u.count,o.start+o.count);for(let g=h,_=f;g<_;g++)Mr.fromBufferAttribute(u,g),Jl(Mr,g,c,s,e,t,this)}}updateMorphTargets(){const t=this.geometry.morphAttributes,n=Object.keys(t);if(n.length>0){const s=t[n[0]];if(s!==void 0){this.morphTargetInfluences=[],this.morphTargetDictionary={};for(let r=0,o=s.length;r<o;r++){const a=s[r].name||String(r);this.morphTargetInfluences.push(0),this.morphTargetDictionary[a]=r}}}}}function Jl(i,e,t,n,s,r,o){const a=mc.distanceSqToPoint(i);if(a<t){const c=new B;mc.closestPointToPoint(i,c),c.applyMatrix4(n);const l=s.ray.origin.distanceTo(c);if(l<s.near||l>s.far)return;r.push({distance:l,distanceToRay:Math.sqrt(a),point:c,index:e,face:null,faceIndex:null,barycoord:null,object:o})}}class bg extends Dt{constructor(e,t,n,s,r,o,a,c,l){super(e,t,n,s,r,o,a,c,l),this.isCanvasTexture=!0,this.needsUpdate=!0}}class td extends Dt{constructor(e,t,n=bi,s,r,o,a=jt,c=jt,l,d=ks,u=1){if(d!==ks&&d!==zs)throw new Error("DepthTexture format must be either THREE.DepthFormat or THREE.DepthStencilFormat");const h={width:e,height:t,depth:u};super(h,s,r,o,a,c,d,n,l),this.isDepthTexture=!0,this.flipY=!1,this.generateMipmaps=!1,this.compareFunction=null}copy(e){return super.copy(e),this.source=new Uc(Object.assign({},e.image)),this.compareFunction=e.compareFunction,this}toJSON(e){const t=super.toJSON(e);return this.compareFunction!==null&&(t.compareFunction=this.compareFunction),t}}class kc extends ht{constructor(e=1,t=32,n=0,s=Math.PI*2){super(),this.type="CircleGeometry",this.parameters={radius:e,segments:t,thetaStart:n,thetaLength:s},t=Math.max(3,t);const r=[],o=[],a=[],c=[],l=new B,d=new Ge;o.push(0,0,0),a.push(0,0,1),c.push(.5,.5);for(let u=0,h=3;u<=t;u++,h+=3){const f=n+u/t*s;l.x=e*Math.cos(f),l.y=e*Math.sin(f),o.push(l.x,l.y,l.z),a.push(0,0,1),d.x=(o[h]/e+1)/2,d.y=(o[h+1]/e+1)/2,c.push(d.x,d.y)}for(let u=1;u<=t;u++)r.push(u,u+1,0);this.setIndex(r),this.setAttribute("position",new dt(o,3)),this.setAttribute("normal",new dt(a,3)),this.setAttribute("uv",new dt(c,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new kc(e.radius,e.segments,e.thetaStart,e.thetaLength)}}class oo extends ht{constructor(e=1,t=1,n=1,s=32,r=1,o=!1,a=0,c=Math.PI*2){super(),this.type="CylinderGeometry",this.parameters={radiusTop:e,radiusBottom:t,height:n,radialSegments:s,heightSegments:r,openEnded:o,thetaStart:a,thetaLength:c};const l=this;s=Math.floor(s),r=Math.floor(r);const d=[],u=[],h=[],f=[];let g=0;const _=[],m=n/2;let p=0;E(),o===!1&&(e>0&&S(!0),t>0&&S(!1)),this.setIndex(d),this.setAttribute("position",new dt(u,3)),this.setAttribute("normal",new dt(h,3)),this.setAttribute("uv",new dt(f,2));function E(){const y=new B,A=new B;let T=0;const C=(t-e)/n;for(let I=0;I<=r;I++){const x=[],v=I/r,b=v*(t-e)+e;for(let P=0;P<=s;P++){const N=P/s,k=N*c+a,K=Math.sin(k),Q=Math.cos(k);A.x=b*K,A.y=-v*n+m,A.z=b*Q,u.push(A.x,A.y,A.z),y.set(K,C,Q).normalize(),h.push(y.x,y.y,y.z),f.push(N,1-v),x.push(g++)}_.push(x)}for(let I=0;I<s;I++)for(let x=0;x<r;x++){const v=_[x][I],b=_[x+1][I],P=_[x+1][I+1],N=_[x][I+1];(e>0||x!==0)&&(d.push(v,b,N),T+=3),(t>0||x!==r-1)&&(d.push(b,P,N),T+=3)}l.addGroup(p,T,0),p+=T}function S(y){const A=g,T=new Ge,C=new B;let I=0;const x=y===!0?e:t,v=y===!0?1:-1;for(let P=1;P<=s;P++)u.push(0,m*v,0),h.push(0,v,0),f.push(.5,.5),g++;const b=g;for(let P=0;P<=s;P++){const k=P/s*c+a,K=Math.cos(k),Q=Math.sin(k);C.x=x*Q,C.y=m*v,C.z=x*K,u.push(C.x,C.y,C.z),h.push(0,v,0),T.x=K*.5+.5,T.y=Q*.5*v+.5,f.push(T.x,T.y),g++}for(let P=0;P<s;P++){const N=A+P,k=b+P;y===!0?d.push(k,k+1,N):d.push(k+1,k,N),I+=3}l.addGroup(p,I,y===!0?1:2),p+=I}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new oo(e.radiusTop,e.radiusBottom,e.height,e.radialSegments,e.heightSegments,e.openEnded,e.thetaStart,e.thetaLength)}}class ls extends ht{constructor(e=1,t=1,n=1,s=1){super(),this.type="PlaneGeometry",this.parameters={width:e,height:t,widthSegments:n,heightSegments:s};const r=e/2,o=t/2,a=Math.floor(n),c=Math.floor(s),l=a+1,d=c+1,u=e/a,h=t/c,f=[],g=[],_=[],m=[];for(let p=0;p<d;p++){const E=p*h-o;for(let S=0;S<l;S++){const y=S*u-r;g.push(y,-E,0),_.push(0,0,1),m.push(S/a),m.push(1-p/c)}}for(let p=0;p<c;p++)for(let E=0;E<a;E++){const S=E+l*p,y=E+l*(p+1),A=E+1+l*(p+1),T=E+1+l*p;f.push(S,y,T),f.push(y,A,T)}this.setIndex(f),this.setAttribute("position",new dt(g,3)),this.setAttribute("normal",new dt(_,3)),this.setAttribute("uv",new dt(m,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new ls(e.width,e.height,e.widthSegments,e.heightSegments)}}class ao extends ht{constructor(e=1,t=32,n=16,s=0,r=Math.PI*2,o=0,a=Math.PI){super(),this.type="SphereGeometry",this.parameters={radius:e,widthSegments:t,heightSegments:n,phiStart:s,phiLength:r,thetaStart:o,thetaLength:a},t=Math.max(3,Math.floor(t)),n=Math.max(2,Math.floor(n));const c=Math.min(o+a,Math.PI);let l=0;const d=[],u=new B,h=new B,f=[],g=[],_=[],m=[];for(let p=0;p<=n;p++){const E=[],S=p/n;let y=0;p===0&&o===0?y=.5/t:p===n&&c===Math.PI&&(y=-.5/t);for(let A=0;A<=t;A++){const T=A/t;u.x=-e*Math.cos(s+T*r)*Math.sin(o+S*a),u.y=e*Math.cos(o+S*a),u.z=e*Math.sin(s+T*r)*Math.sin(o+S*a),g.push(u.x,u.y,u.z),h.copy(u).normalize(),_.push(h.x,h.y,h.z),m.push(T+y,1-S),E.push(l++)}d.push(E)}for(let p=0;p<n;p++)for(let E=0;E<t;E++){const S=d[p][E+1],y=d[p][E],A=d[p+1][E],T=d[p+1][E+1];(p!==0||o>0)&&f.push(S,y,T),(p!==n-1||c<Math.PI)&&f.push(y,A,T)}this.setIndex(f),this.setAttribute("position",new dt(g,3)),this.setAttribute("normal",new dt(_,3)),this.setAttribute("uv",new dt(m,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new ao(e.radius,e.widthSegments,e.heightSegments,e.phiStart,e.phiLength,e.thetaStart,e.thetaLength)}}class Jr extends ht{constructor(e=1,t=.4,n=12,s=48,r=Math.PI*2){super(),this.type="TorusGeometry",this.parameters={radius:e,tube:t,radialSegments:n,tubularSegments:s,arc:r},n=Math.floor(n),s=Math.floor(s);const o=[],a=[],c=[],l=[],d=new B,u=new B,h=new B;for(let f=0;f<=n;f++)for(let g=0;g<=s;g++){const _=g/s*r,m=f/n*Math.PI*2;u.x=(e+t*Math.cos(m))*Math.cos(_),u.y=(e+t*Math.cos(m))*Math.sin(_),u.z=t*Math.sin(m),a.push(u.x,u.y,u.z),d.x=e*Math.cos(_),d.y=e*Math.sin(_),h.subVectors(u,d).normalize(),c.push(h.x,h.y,h.z),l.push(g/s),l.push(f/n)}for(let f=1;f<=n;f++)for(let g=1;g<=s;g++){const _=(s+1)*f+g-1,m=(s+1)*(f-1)+g-1,p=(s+1)*(f-1)+g,E=(s+1)*f+g;o.push(_,m,E),o.push(m,p,E)}this.setIndex(o),this.setAttribute("position",new dt(a,3)),this.setAttribute("normal",new dt(c,3)),this.setAttribute("uv",new dt(l,2))}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}static fromJSON(e){return new Jr(e.radius,e.tube,e.radialSegments,e.tubularSegments,e.arc)}}class Eg extends ht{constructor(e=null){if(super(),this.type="WireframeGeometry",this.parameters={geometry:e},e!==null){const t=[],n=new Set,s=new B,r=new B;if(e.index!==null){const o=e.attributes.position,a=e.index;let c=e.groups;c.length===0&&(c=[{start:0,count:a.count,materialIndex:0}]);for(let l=0,d=c.length;l<d;++l){const u=c[l],h=u.start,f=u.count;for(let g=h,_=h+f;g<_;g+=3)for(let m=0;m<3;m++){const p=a.getX(g+m),E=a.getX(g+(m+1)%3);s.fromBufferAttribute(o,p),r.fromBufferAttribute(o,E),Ql(s,r,n)===!0&&(t.push(s.x,s.y,s.z),t.push(r.x,r.y,r.z))}}}else{const o=e.attributes.position;for(let a=0,c=o.count/3;a<c;a++)for(let l=0;l<3;l++){const d=3*a+l,u=3*a+(l+1)%3;s.fromBufferAttribute(o,d),r.fromBufferAttribute(o,u),Ql(s,r,n)===!0&&(t.push(s.x,s.y,s.z),t.push(r.x,r.y,r.z))}}this.setAttribute("position",new dt(t,3))}}copy(e){return super.copy(e),this.parameters=Object.assign({},e.parameters),this}}function Ql(i,e,t){const n=`${i.x},${i.y},${i.z}-${e.x},${e.y},${e.z}`,s=`${e.x},${e.y},${e.z}-${i.x},${i.y},${i.z}`;return t.has(n)===!0||t.has(s)===!0?!1:(t.add(n),t.add(s),!0)}class Qr extends ii{constructor(e){super(),this.isMeshStandardMaterial=!0,this.type="MeshStandardMaterial",this.defines={STANDARD:""},this.color=new Oe(16777215),this.roughness=1,this.metalness=0,this.map=null,this.lightMap=null,this.lightMapIntensity=1,this.aoMap=null,this.aoMapIntensity=1,this.emissive=new Oe(0),this.emissiveIntensity=1,this.emissiveMap=null,this.bumpMap=null,this.bumpScale=1,this.normalMap=null,this.normalMapType=zh,this.normalScale=new Ge(1,1),this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.roughnessMap=null,this.metalnessMap=null,this.alphaMap=null,this.envMap=null,this.envMapRotation=new Sn,this.envMapIntensity=1,this.wireframe=!1,this.wireframeLinewidth=1,this.wireframeLinecap="round",this.wireframeLinejoin="round",this.flatShading=!1,this.fog=!0,this.setValues(e)}copy(e){return super.copy(e),this.defines={STANDARD:""},this.color.copy(e.color),this.roughness=e.roughness,this.metalness=e.metalness,this.map=e.map,this.lightMap=e.lightMap,this.lightMapIntensity=e.lightMapIntensity,this.aoMap=e.aoMap,this.aoMapIntensity=e.aoMapIntensity,this.emissive.copy(e.emissive),this.emissiveMap=e.emissiveMap,this.emissiveIntensity=e.emissiveIntensity,this.bumpMap=e.bumpMap,this.bumpScale=e.bumpScale,this.normalMap=e.normalMap,this.normalMapType=e.normalMapType,this.normalScale.copy(e.normalScale),this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.roughnessMap=e.roughnessMap,this.metalnessMap=e.metalnessMap,this.alphaMap=e.alphaMap,this.envMap=e.envMap,this.envMapRotation.copy(e.envMapRotation),this.envMapIntensity=e.envMapIntensity,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this.wireframeLinecap=e.wireframeLinecap,this.wireframeLinejoin=e.wireframeLinejoin,this.flatShading=e.flatShading,this.fog=e.fog,this}}class Tg extends ii{constructor(e){super(),this.isMeshDepthMaterial=!0,this.type="MeshDepthMaterial",this.depthPacking=ym,this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.wireframe=!1,this.wireframeLinewidth=1,this.setValues(e)}copy(e){return super.copy(e),this.depthPacking=e.depthPacking,this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this.wireframe=e.wireframe,this.wireframeLinewidth=e.wireframeLinewidth,this}}class Ag extends ii{constructor(e){super(),this.isMeshDistanceMaterial=!0,this.type="MeshDistanceMaterial",this.map=null,this.alphaMap=null,this.displacementMap=null,this.displacementScale=1,this.displacementBias=0,this.setValues(e)}copy(e){return super.copy(e),this.map=e.map,this.alphaMap=e.alphaMap,this.displacementMap=e.displacementMap,this.displacementScale=e.displacementScale,this.displacementBias=e.displacementBias,this}}class nd extends yt{constructor(e,t=1){super(),this.isLight=!0,this.type="Light",this.color=new Oe(e),this.intensity=t}dispose(){}copy(e,t){return super.copy(e,t),this.color.copy(e.color),this.intensity=e.intensity,this}toJSON(e){const t=super.toJSON(e);return t.object.color=this.color.getHex(),t.object.intensity=this.intensity,this.groundColor!==void 0&&(t.object.groundColor=this.groundColor.getHex()),this.distance!==void 0&&(t.object.distance=this.distance),this.angle!==void 0&&(t.object.angle=this.angle),this.decay!==void 0&&(t.object.decay=this.decay),this.penumbra!==void 0&&(t.object.penumbra=this.penumbra),this.shadow!==void 0&&(t.object.shadow=this.shadow.toJSON()),this.target!==void 0&&(t.object.target=this.target.uuid),t}}class Cg extends nd{constructor(e,t,n){super(e,n),this.isHemisphereLight=!0,this.type="HemisphereLight",this.position.copy(yt.DEFAULT_UP),this.updateMatrix(),this.groundColor=new Oe(t)}copy(e,t){return super.copy(e,t),this.groundColor.copy(e.groundColor),this}}const Ko=new nt,eu=new B,tu=new B;class Rg{constructor(e){this.camera=e,this.intensity=1,this.bias=0,this.normalBias=0,this.radius=1,this.blurSamples=8,this.mapSize=new Ge(512,512),this.mapType=xn,this.map=null,this.mapPass=null,this.matrix=new nt,this.autoUpdate=!0,this.needsUpdate=!1,this._frustum=new Bc,this._frameExtents=new Ge(1,1),this._viewportCount=1,this._viewports=[new lt(0,0,1,1)]}getViewportCount(){return this._viewportCount}getFrustum(){return this._frustum}updateMatrices(e){const t=this.camera,n=this.matrix;eu.setFromMatrixPosition(e.matrixWorld),t.position.copy(eu),tu.setFromMatrixPosition(e.target.matrixWorld),t.lookAt(tu),t.updateMatrixWorld(),Ko.multiplyMatrices(t.projectionMatrix,t.matrixWorldInverse),this._frustum.setFromProjectionMatrix(Ko),n.set(.5,0,0,.5,0,.5,0,.5,0,0,.5,.5,0,0,0,1),n.multiply(Ko)}getViewport(e){return this._viewports[e]}getFrameExtents(){return this._frameExtents}dispose(){this.map&&this.map.dispose(),this.mapPass&&this.mapPass.dispose()}copy(e){return this.camera=e.camera.clone(),this.intensity=e.intensity,this.bias=e.bias,this.radius=e.radius,this.autoUpdate=e.autoUpdate,this.needsUpdate=e.needsUpdate,this.normalBias=e.normalBias,this.blurSamples=e.blurSamples,this.mapSize.copy(e.mapSize),this}clone(){return new this.constructor().copy(this)}toJSON(){const e={};return this.intensity!==1&&(e.intensity=this.intensity),this.bias!==0&&(e.bias=this.bias),this.normalBias!==0&&(e.normalBias=this.normalBias),this.radius!==1&&(e.radius=this.radius),(this.mapSize.x!==512||this.mapSize.y!==512)&&(e.mapSize=this.mapSize.toArray()),e.camera=this.camera.toJSON(!1).object,delete e.camera.matrix,e}}class id extends $h{constructor(e=-1,t=1,n=1,s=-1,r=.1,o=2e3){super(),this.isOrthographicCamera=!0,this.type="OrthographicCamera",this.zoom=1,this.view=null,this.left=e,this.right=t,this.top=n,this.bottom=s,this.near=r,this.far=o,this.updateProjectionMatrix()}copy(e,t){return super.copy(e,t),this.left=e.left,this.right=e.right,this.top=e.top,this.bottom=e.bottom,this.near=e.near,this.far=e.far,this.zoom=e.zoom,this.view=e.view===null?null:Object.assign({},e.view),this}setViewOffset(e,t,n,s,r,o){this.view===null&&(this.view={enabled:!0,fullWidth:1,fullHeight:1,offsetX:0,offsetY:0,width:1,height:1}),this.view.enabled=!0,this.view.fullWidth=e,this.view.fullHeight=t,this.view.offsetX=n,this.view.offsetY=s,this.view.width=r,this.view.height=o,this.updateProjectionMatrix()}clearViewOffset(){this.view!==null&&(this.view.enabled=!1),this.updateProjectionMatrix()}updateProjectionMatrix(){const e=(this.right-this.left)/(2*this.zoom),t=(this.top-this.bottom)/(2*this.zoom),n=(this.right+this.left)/2,s=(this.top+this.bottom)/2;let r=n-e,o=n+e,a=s+t,c=s-t;if(this.view!==null&&this.view.enabled){const l=(this.right-this.left)/this.view.fullWidth/this.zoom,d=(this.top-this.bottom)/this.view.fullHeight/this.zoom;r+=l*this.view.offsetX,o=r+l*this.view.width,a-=d*this.view.offsetY,c=a-d*this.view.height}this.projectionMatrix.makeOrthographic(r,o,a,c,this.near,this.far,this.coordinateSystem),this.projectionMatrixInverse.copy(this.projectionMatrix).invert()}toJSON(e){const t=super.toJSON(e);return t.object.zoom=this.zoom,t.object.left=this.left,t.object.right=this.right,t.object.top=this.top,t.object.bottom=this.bottom,t.object.near=this.near,t.object.far=this.far,this.view!==null&&(t.object.view=Object.assign({},this.view)),t}}class wg extends Rg{constructor(){super(new id(-5,5,5,-5,.5,500)),this.isDirectionalLightShadow=!0}}class Pg extends nd{constructor(e,t){super(e,t),this.isDirectionalLight=!0,this.type="DirectionalLight",this.position.copy(yt.DEFAULT_UP),this.updateMatrix(),this.target=new yt,this.shadow=new wg}dispose(){this.shadow.dispose()}copy(e){return super.copy(e),this.target=e.target.clone(),this.shadow=e.shadow.clone(),this}}class Lg extends ht{constructor(){super(),this.isInstancedBufferGeometry=!0,this.type="InstancedBufferGeometry",this.instanceCount=1/0}copy(e){return super.copy(e),this.instanceCount=e.instanceCount,this}toJSON(){const e=super.toJSON();return e.instanceCount=this.instanceCount,e.isInstancedBufferGeometry=!0,e}}class Ig extends Qt{constructor(e=[]){super(),this.isArrayCamera=!0,this.isMultiViewCamera=!1,this.cameras=e}}class Gs extends Kh{constructor(e,t,n=1){super(e,t),this.isInstancedInterleavedBuffer=!0,this.meshPerAttribute=n}copy(e){return super.copy(e),this.meshPerAttribute=e.meshPerAttribute,this}clone(e){const t=super.clone(e);return t.meshPerAttribute=this.meshPerAttribute,t}toJSON(e){const t=super.toJSON(e);return t.isInstancedInterleavedBuffer=!0,t.meshPerAttribute=this.meshPerAttribute,t}}const nu=new nt;class Dg{constructor(e,t,n=0,s=1/0){this.ray=new ro(e,t),this.near=n,this.far=s,this.camera=null,this.layers=new Fc,this.params={Mesh:{},Line:{threshold:1},LOD:{},Points:{threshold:1},Sprite:{}}}set(e,t){this.ray.set(e,t)}setFromCamera(e,t){t.isPerspectiveCamera?(this.ray.origin.setFromMatrixPosition(t.matrixWorld),this.ray.direction.set(e.x,e.y,.5).unproject(t).sub(this.ray.origin).normalize(),this.camera=t):t.isOrthographicCamera?(this.ray.origin.set(e.x,e.y,(t.near+t.far)/(t.near-t.far)).unproject(t),this.ray.direction.set(0,0,-1).transformDirection(t.matrixWorld),this.camera=t):console.error("THREE.Raycaster: Unsupported camera type: "+t.type)}setFromXRController(e){return nu.identity().extractRotation(e.matrixWorld),this.ray.origin.setFromMatrixPosition(e.matrixWorld),this.ray.direction.set(0,0,-1).applyMatrix4(nu),this}intersectObject(e,t=!0,n=[]){return gc(e,this,n,t),n.sort(iu),n}intersectObjects(e,t=!0,n=[]){for(let s=0,r=e.length;s<r;s++)gc(e[s],this,n,t);return n.sort(iu),n}}function iu(i,e){return i.distance-e.distance}function gc(i,e,t,n){let s=!0;if(i.layers.test(e.layers)&&i.raycast(e,t)===!1&&(s=!1),s===!0&&n===!0){const r=i.children;for(let o=0,a=r.length;o<a;o++)gc(r[o],e,t,!0)}}const su=new B,br=new B;class Ng{constructor(e=new B,t=new B){this.start=e,this.end=t}set(e,t){return this.start.copy(e),this.end.copy(t),this}copy(e){return this.start.copy(e.start),this.end.copy(e.end),this}getCenter(e){return e.addVectors(this.start,this.end).multiplyScalar(.5)}delta(e){return e.subVectors(this.end,this.start)}distanceSq(){return this.start.distanceToSquared(this.end)}distance(){return this.start.distanceTo(this.end)}at(e,t){return this.delta(t).multiplyScalar(e).add(this.start)}closestPointToPointParameter(e,t){su.subVectors(e,this.start),br.subVectors(this.end,this.start);const n=br.dot(br);let r=br.dot(su)/n;return t&&(r=Ze(r,0,1)),r}closestPointToPoint(e,t,n){const s=this.closestPointToPointParameter(e,t);return this.delta(n).multiplyScalar(s).add(this.start)}applyMatrix4(e){return this.start.applyMatrix4(e),this.end.applyMatrix4(e),this}equals(e){return e.start.equals(this.start)&&e.end.equals(this.end)}clone(){return new this.constructor().copy(this)}}function ru(i,e,t,n){const s=Ug(n);switch(t){case Fh:return i*e;case Pc:return i*e/s.components*s.byteLength;case Lc:return i*e/s.components*s.byteLength;case Bh:return i*e*2/s.components*s.byteLength;case Ic:return i*e*2/s.components*s.byteLength;case Oh:return i*e*3/s.components*s.byteLength;case hn:return i*e*4/s.components*s.byteLength;case Dc:return i*e*4/s.components*s.byteLength;case Nr:case Ur:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case Fr:case Or:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case Ga:case Wa:return Math.max(i,16)*Math.max(e,8)/4;case Ha:case Va:return Math.max(i,8)*Math.max(e,8)/2;case Xa:case qa:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*8;case Ya:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case $a:return Math.floor((i+3)/4)*Math.floor((e+3)/4)*16;case ja:return Math.floor((i+4)/5)*Math.floor((e+3)/4)*16;case Za:return Math.floor((i+4)/5)*Math.floor((e+4)/5)*16;case Ka:return Math.floor((i+5)/6)*Math.floor((e+4)/5)*16;case Ja:return Math.floor((i+5)/6)*Math.floor((e+5)/6)*16;case Qa:return Math.floor((i+7)/8)*Math.floor((e+4)/5)*16;case ec:return Math.floor((i+7)/8)*Math.floor((e+5)/6)*16;case tc:return Math.floor((i+7)/8)*Math.floor((e+7)/8)*16;case nc:return Math.floor((i+9)/10)*Math.floor((e+4)/5)*16;case ic:return Math.floor((i+9)/10)*Math.floor((e+5)/6)*16;case sc:return Math.floor((i+9)/10)*Math.floor((e+7)/8)*16;case rc:return Math.floor((i+9)/10)*Math.floor((e+9)/10)*16;case oc:return Math.floor((i+11)/12)*Math.floor((e+9)/10)*16;case ac:return Math.floor((i+11)/12)*Math.floor((e+11)/12)*16;case Br:case cc:case lc:return Math.ceil(i/4)*Math.ceil(e/4)*16;case kh:case uc:return Math.ceil(i/4)*Math.ceil(e/4)*8;case hc:case dc:return Math.ceil(i/4)*Math.ceil(e/4)*16}throw new Error(`Unable to determine texture byte length for ${t} format.`)}function Ug(i){switch(i){case xn:case Dh:return{byteLength:1,components:1};case Os:case Nh:case Ws:return{byteLength:2,components:1};case Rc:case wc:return{byteLength:2,components:4};case bi:case Cc:case _n:return{byteLength:4,components:1};case Uh:return{byteLength:4,components:3}}throw new Error(`Unknown texture type ${i}.`)}typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("register",{detail:{revision:Ac}}));typeof window<"u"&&(window.__THREE__?console.warn("WARNING: Multiple instances of Three.js being imported."):window.__THREE__=Ac);/**
 * @license
 * Copyright 2010-2025 Three.js Authors
 * SPDX-License-Identifier: MIT
 */function sd(){let i=null,e=!1,t=null,n=null;function s(r,o){t(r,o),n=i.requestAnimationFrame(s)}return{start:function(){e!==!0&&t!==null&&(n=i.requestAnimationFrame(s),e=!0)},stop:function(){i.cancelAnimationFrame(n),e=!1},setAnimationLoop:function(r){t=r},setContext:function(r){i=r}}}function Fg(i){const e=new WeakMap;function t(a,c){const l=a.array,d=a.usage,u=l.byteLength,h=i.createBuffer();i.bindBuffer(c,h),i.bufferData(c,l,d),a.onUploadCallback();let f;if(l instanceof Float32Array)f=i.FLOAT;else if(l instanceof Uint16Array)a.isFloat16BufferAttribute?f=i.HALF_FLOAT:f=i.UNSIGNED_SHORT;else if(l instanceof Int16Array)f=i.SHORT;else if(l instanceof Uint32Array)f=i.UNSIGNED_INT;else if(l instanceof Int32Array)f=i.INT;else if(l instanceof Int8Array)f=i.BYTE;else if(l instanceof Uint8Array)f=i.UNSIGNED_BYTE;else if(l instanceof Uint8ClampedArray)f=i.UNSIGNED_BYTE;else throw new Error("THREE.WebGLAttributes: Unsupported buffer data format: "+l);return{buffer:h,type:f,bytesPerElement:l.BYTES_PER_ELEMENT,version:a.version,size:u}}function n(a,c,l){const d=c.array,u=c.updateRanges;if(i.bindBuffer(l,a),u.length===0)i.bufferSubData(l,0,d);else{u.sort((f,g)=>f.start-g.start);let h=0;for(let f=1;f<u.length;f++){const g=u[h],_=u[f];_.start<=g.start+g.count+1?g.count=Math.max(g.count,_.start+_.count-g.start):(++h,u[h]=_)}u.length=h+1;for(let f=0,g=u.length;f<g;f++){const _=u[f];i.bufferSubData(l,_.start*d.BYTES_PER_ELEMENT,d,_.start,_.count)}c.clearUpdateRanges()}c.onUploadCallback()}function s(a){return a.isInterleavedBufferAttribute&&(a=a.data),e.get(a)}function r(a){a.isInterleavedBufferAttribute&&(a=a.data);const c=e.get(a);c&&(i.deleteBuffer(c.buffer),e.delete(a))}function o(a,c){if(a.isInterleavedBufferAttribute&&(a=a.data),a.isGLBufferAttribute){const d=e.get(a);(!d||d.version<a.version)&&e.set(a,{buffer:a.buffer,type:a.type,bytesPerElement:a.elementSize,version:a.version});return}const l=e.get(a);if(l===void 0)e.set(a,t(a,c));else if(l.version<a.version){if(l.size!==a.array.byteLength)throw new Error("THREE.WebGLAttributes: The size of the buffer attribute's array buffer does not match the original size. Resizing buffer attributes is not supported.");n(l.buffer,a,c),l.version=a.version}}return{get:s,remove:r,update:o}}var Og=`#ifdef USE_ALPHAHASH
	if ( diffuseColor.a < getAlphaHashThreshold( vPosition ) ) discard;
#endif`,Bg=`#ifdef USE_ALPHAHASH
	const float ALPHA_HASH_SCALE = 0.05;
	float hash2D( vec2 value ) {
		return fract( 1.0e4 * sin( 17.0 * value.x + 0.1 * value.y ) * ( 0.1 + abs( sin( 13.0 * value.y + value.x ) ) ) );
	}
	float hash3D( vec3 value ) {
		return hash2D( vec2( hash2D( value.xy ), value.z ) );
	}
	float getAlphaHashThreshold( vec3 position ) {
		float maxDeriv = max(
			length( dFdx( position.xyz ) ),
			length( dFdy( position.xyz ) )
		);
		float pixScale = 1.0 / ( ALPHA_HASH_SCALE * maxDeriv );
		vec2 pixScales = vec2(
			exp2( floor( log2( pixScale ) ) ),
			exp2( ceil( log2( pixScale ) ) )
		);
		vec2 alpha = vec2(
			hash3D( floor( pixScales.x * position.xyz ) ),
			hash3D( floor( pixScales.y * position.xyz ) )
		);
		float lerpFactor = fract( log2( pixScale ) );
		float x = ( 1.0 - lerpFactor ) * alpha.x + lerpFactor * alpha.y;
		float a = min( lerpFactor, 1.0 - lerpFactor );
		vec3 cases = vec3(
			x * x / ( 2.0 * a * ( 1.0 - a ) ),
			( x - 0.5 * a ) / ( 1.0 - a ),
			1.0 - ( ( 1.0 - x ) * ( 1.0 - x ) / ( 2.0 * a * ( 1.0 - a ) ) )
		);
		float threshold = ( x < ( 1.0 - a ) )
			? ( ( x < a ) ? cases.x : cases.y )
			: cases.z;
		return clamp( threshold , 1.0e-6, 1.0 );
	}
#endif`,kg=`#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, vAlphaMapUv ).g;
#endif`,zg=`#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,Hg=`#ifdef USE_ALPHATEST
	#ifdef ALPHA_TO_COVERAGE
	diffuseColor.a = smoothstep( alphaTest, alphaTest + fwidth( diffuseColor.a ), diffuseColor.a );
	if ( diffuseColor.a == 0.0 ) discard;
	#else
	if ( diffuseColor.a < alphaTest ) discard;
	#endif
#endif`,Gg=`#ifdef USE_ALPHATEST
	uniform float alphaTest;
#endif`,Vg=`#ifdef USE_AOMAP
	float ambientOcclusion = ( texture2D( aoMap, vAoMapUv ).r - 1.0 ) * aoMapIntensity + 1.0;
	reflectedLight.indirectDiffuse *= ambientOcclusion;
	#if defined( USE_CLEARCOAT ) 
		clearcoatSpecularIndirect *= ambientOcclusion;
	#endif
	#if defined( USE_SHEEN ) 
		sheenSpecularIndirect *= ambientOcclusion;
	#endif
	#if defined( USE_ENVMAP ) && defined( STANDARD )
		float dotNV = saturate( dot( geometryNormal, geometryViewDir ) );
		reflectedLight.indirectSpecular *= computeSpecularOcclusion( dotNV, ambientOcclusion, material.roughness );
	#endif
#endif`,Wg=`#ifdef USE_AOMAP
	uniform sampler2D aoMap;
	uniform float aoMapIntensity;
#endif`,Xg=`#ifdef USE_BATCHING
	#if ! defined( GL_ANGLE_multi_draw )
	#define gl_DrawID _gl_DrawID
	uniform int _gl_DrawID;
	#endif
	uniform highp sampler2D batchingTexture;
	uniform highp usampler2D batchingIdTexture;
	mat4 getBatchingMatrix( const in float i ) {
		int size = textureSize( batchingTexture, 0 ).x;
		int j = int( i ) * 4;
		int x = j % size;
		int y = j / size;
		vec4 v1 = texelFetch( batchingTexture, ivec2( x, y ), 0 );
		vec4 v2 = texelFetch( batchingTexture, ivec2( x + 1, y ), 0 );
		vec4 v3 = texelFetch( batchingTexture, ivec2( x + 2, y ), 0 );
		vec4 v4 = texelFetch( batchingTexture, ivec2( x + 3, y ), 0 );
		return mat4( v1, v2, v3, v4 );
	}
	float getIndirectIndex( const in int i ) {
		int size = textureSize( batchingIdTexture, 0 ).x;
		int x = i % size;
		int y = i / size;
		return float( texelFetch( batchingIdTexture, ivec2( x, y ), 0 ).r );
	}
#endif
#ifdef USE_BATCHING_COLOR
	uniform sampler2D batchingColorTexture;
	vec3 getBatchingColor( const in float i ) {
		int size = textureSize( batchingColorTexture, 0 ).x;
		int j = int( i );
		int x = j % size;
		int y = j / size;
		return texelFetch( batchingColorTexture, ivec2( x, y ), 0 ).rgb;
	}
#endif`,qg=`#ifdef USE_BATCHING
	mat4 batchingMatrix = getBatchingMatrix( getIndirectIndex( gl_DrawID ) );
#endif`,Yg=`vec3 transformed = vec3( position );
#ifdef USE_ALPHAHASH
	vPosition = vec3( position );
#endif`,$g=`vec3 objectNormal = vec3( normal );
#ifdef USE_TANGENT
	vec3 objectTangent = vec3( tangent.xyz );
#endif`,jg=`float G_BlinnPhong_Implicit( ) {
	return 0.25;
}
float D_BlinnPhong( const in float shininess, const in float dotNH ) {
	return RECIPROCAL_PI * ( shininess * 0.5 + 1.0 ) * pow( dotNH, shininess );
}
vec3 BRDF_BlinnPhong( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in vec3 specularColor, const in float shininess ) {
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNH = saturate( dot( normal, halfDir ) );
	float dotVH = saturate( dot( viewDir, halfDir ) );
	vec3 F = F_Schlick( specularColor, 1.0, dotVH );
	float G = G_BlinnPhong_Implicit( );
	float D = D_BlinnPhong( shininess, dotNH );
	return F * ( G * D );
} // validated`,Zg=`#ifdef USE_IRIDESCENCE
	const mat3 XYZ_TO_REC709 = mat3(
		 3.2404542, -0.9692660,  0.0556434,
		-1.5371385,  1.8760108, -0.2040259,
		-0.4985314,  0.0415560,  1.0572252
	);
	vec3 Fresnel0ToIor( vec3 fresnel0 ) {
		vec3 sqrtF0 = sqrt( fresnel0 );
		return ( vec3( 1.0 ) + sqrtF0 ) / ( vec3( 1.0 ) - sqrtF0 );
	}
	vec3 IorToFresnel0( vec3 transmittedIor, float incidentIor ) {
		return pow2( ( transmittedIor - vec3( incidentIor ) ) / ( transmittedIor + vec3( incidentIor ) ) );
	}
	float IorToFresnel0( float transmittedIor, float incidentIor ) {
		return pow2( ( transmittedIor - incidentIor ) / ( transmittedIor + incidentIor ));
	}
	vec3 evalSensitivity( float OPD, vec3 shift ) {
		float phase = 2.0 * PI * OPD * 1.0e-9;
		vec3 val = vec3( 5.4856e-13, 4.4201e-13, 5.2481e-13 );
		vec3 pos = vec3( 1.6810e+06, 1.7953e+06, 2.2084e+06 );
		vec3 var = vec3( 4.3278e+09, 9.3046e+09, 6.6121e+09 );
		vec3 xyz = val * sqrt( 2.0 * PI * var ) * cos( pos * phase + shift ) * exp( - pow2( phase ) * var );
		xyz.x += 9.7470e-14 * sqrt( 2.0 * PI * 4.5282e+09 ) * cos( 2.2399e+06 * phase + shift[ 0 ] ) * exp( - 4.5282e+09 * pow2( phase ) );
		xyz /= 1.0685e-7;
		vec3 rgb = XYZ_TO_REC709 * xyz;
		return rgb;
	}
	vec3 evalIridescence( float outsideIOR, float eta2, float cosTheta1, float thinFilmThickness, vec3 baseF0 ) {
		vec3 I;
		float iridescenceIOR = mix( outsideIOR, eta2, smoothstep( 0.0, 0.03, thinFilmThickness ) );
		float sinTheta2Sq = pow2( outsideIOR / iridescenceIOR ) * ( 1.0 - pow2( cosTheta1 ) );
		float cosTheta2Sq = 1.0 - sinTheta2Sq;
		if ( cosTheta2Sq < 0.0 ) {
			return vec3( 1.0 );
		}
		float cosTheta2 = sqrt( cosTheta2Sq );
		float R0 = IorToFresnel0( iridescenceIOR, outsideIOR );
		float R12 = F_Schlick( R0, 1.0, cosTheta1 );
		float T121 = 1.0 - R12;
		float phi12 = 0.0;
		if ( iridescenceIOR < outsideIOR ) phi12 = PI;
		float phi21 = PI - phi12;
		vec3 baseIOR = Fresnel0ToIor( clamp( baseF0, 0.0, 0.9999 ) );		vec3 R1 = IorToFresnel0( baseIOR, iridescenceIOR );
		vec3 R23 = F_Schlick( R1, 1.0, cosTheta2 );
		vec3 phi23 = vec3( 0.0 );
		if ( baseIOR[ 0 ] < iridescenceIOR ) phi23[ 0 ] = PI;
		if ( baseIOR[ 1 ] < iridescenceIOR ) phi23[ 1 ] = PI;
		if ( baseIOR[ 2 ] < iridescenceIOR ) phi23[ 2 ] = PI;
		float OPD = 2.0 * iridescenceIOR * thinFilmThickness * cosTheta2;
		vec3 phi = vec3( phi21 ) + phi23;
		vec3 R123 = clamp( R12 * R23, 1e-5, 0.9999 );
		vec3 r123 = sqrt( R123 );
		vec3 Rs = pow2( T121 ) * R23 / ( vec3( 1.0 ) - R123 );
		vec3 C0 = R12 + Rs;
		I = C0;
		vec3 Cm = Rs - T121;
		for ( int m = 1; m <= 2; ++ m ) {
			Cm *= r123;
			vec3 Sm = 2.0 * evalSensitivity( float( m ) * OPD, float( m ) * phi );
			I += Cm * Sm;
		}
		return max( I, vec3( 0.0 ) );
	}
#endif`,Kg=`#ifdef USE_BUMPMAP
	uniform sampler2D bumpMap;
	uniform float bumpScale;
	vec2 dHdxy_fwd() {
		vec2 dSTdx = dFdx( vBumpMapUv );
		vec2 dSTdy = dFdy( vBumpMapUv );
		float Hll = bumpScale * texture2D( bumpMap, vBumpMapUv ).x;
		float dBx = bumpScale * texture2D( bumpMap, vBumpMapUv + dSTdx ).x - Hll;
		float dBy = bumpScale * texture2D( bumpMap, vBumpMapUv + dSTdy ).x - Hll;
		return vec2( dBx, dBy );
	}
	vec3 perturbNormalArb( vec3 surf_pos, vec3 surf_norm, vec2 dHdxy, float faceDirection ) {
		vec3 vSigmaX = normalize( dFdx( surf_pos.xyz ) );
		vec3 vSigmaY = normalize( dFdy( surf_pos.xyz ) );
		vec3 vN = surf_norm;
		vec3 R1 = cross( vSigmaY, vN );
		vec3 R2 = cross( vN, vSigmaX );
		float fDet = dot( vSigmaX, R1 ) * faceDirection;
		vec3 vGrad = sign( fDet ) * ( dHdxy.x * R1 + dHdxy.y * R2 );
		return normalize( abs( fDet ) * surf_norm - vGrad );
	}
#endif`,Jg=`#if NUM_CLIPPING_PLANES > 0
	vec4 plane;
	#ifdef ALPHA_TO_COVERAGE
		float distanceToPlane, distanceGradient;
		float clipOpacity = 1.0;
		#pragma unroll_loop_start
		for ( int i = 0; i < UNION_CLIPPING_PLANES; i ++ ) {
			plane = clippingPlanes[ i ];
			distanceToPlane = - dot( vClipPosition, plane.xyz ) + plane.w;
			distanceGradient = fwidth( distanceToPlane ) / 2.0;
			clipOpacity *= smoothstep( - distanceGradient, distanceGradient, distanceToPlane );
			if ( clipOpacity == 0.0 ) discard;
		}
		#pragma unroll_loop_end
		#if UNION_CLIPPING_PLANES < NUM_CLIPPING_PLANES
			float unionClipOpacity = 1.0;
			#pragma unroll_loop_start
			for ( int i = UNION_CLIPPING_PLANES; i < NUM_CLIPPING_PLANES; i ++ ) {
				plane = clippingPlanes[ i ];
				distanceToPlane = - dot( vClipPosition, plane.xyz ) + plane.w;
				distanceGradient = fwidth( distanceToPlane ) / 2.0;
				unionClipOpacity *= 1.0 - smoothstep( - distanceGradient, distanceGradient, distanceToPlane );
			}
			#pragma unroll_loop_end
			clipOpacity *= 1.0 - unionClipOpacity;
		#endif
		diffuseColor.a *= clipOpacity;
		if ( diffuseColor.a == 0.0 ) discard;
	#else
		#pragma unroll_loop_start
		for ( int i = 0; i < UNION_CLIPPING_PLANES; i ++ ) {
			plane = clippingPlanes[ i ];
			if ( dot( vClipPosition, plane.xyz ) > plane.w ) discard;
		}
		#pragma unroll_loop_end
		#if UNION_CLIPPING_PLANES < NUM_CLIPPING_PLANES
			bool clipped = true;
			#pragma unroll_loop_start
			for ( int i = UNION_CLIPPING_PLANES; i < NUM_CLIPPING_PLANES; i ++ ) {
				plane = clippingPlanes[ i ];
				clipped = ( dot( vClipPosition, plane.xyz ) > plane.w ) && clipped;
			}
			#pragma unroll_loop_end
			if ( clipped ) discard;
		#endif
	#endif
#endif`,Qg=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
	uniform vec4 clippingPlanes[ NUM_CLIPPING_PLANES ];
#endif`,e_=`#if NUM_CLIPPING_PLANES > 0
	varying vec3 vClipPosition;
#endif`,t_=`#if NUM_CLIPPING_PLANES > 0
	vClipPosition = - mvPosition.xyz;
#endif`,n_=`#if defined( USE_COLOR_ALPHA )
	diffuseColor *= vColor;
#elif defined( USE_COLOR )
	diffuseColor.rgb *= vColor;
#endif`,i_=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR )
	varying vec3 vColor;
#endif`,s_=`#if defined( USE_COLOR_ALPHA )
	varying vec4 vColor;
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	varying vec3 vColor;
#endif`,r_=`#if defined( USE_COLOR_ALPHA )
	vColor = vec4( 1.0 );
#elif defined( USE_COLOR ) || defined( USE_INSTANCING_COLOR ) || defined( USE_BATCHING_COLOR )
	vColor = vec3( 1.0 );
#endif
#ifdef USE_COLOR
	vColor *= color;
#endif
#ifdef USE_INSTANCING_COLOR
	vColor.xyz *= instanceColor.xyz;
#endif
#ifdef USE_BATCHING_COLOR
	vec3 batchingColor = getBatchingColor( getIndirectIndex( gl_DrawID ) );
	vColor.xyz *= batchingColor.xyz;
#endif`,o_=`#define PI 3.141592653589793
#define PI2 6.283185307179586
#define PI_HALF 1.5707963267948966
#define RECIPROCAL_PI 0.3183098861837907
#define RECIPROCAL_PI2 0.15915494309189535
#define EPSILON 1e-6
#ifndef saturate
#define saturate( a ) clamp( a, 0.0, 1.0 )
#endif
#define whiteComplement( a ) ( 1.0 - saturate( a ) )
float pow2( const in float x ) { return x*x; }
vec3 pow2( const in vec3 x ) { return x*x; }
float pow3( const in float x ) { return x*x*x; }
float pow4( const in float x ) { float x2 = x*x; return x2*x2; }
float max3( const in vec3 v ) { return max( max( v.x, v.y ), v.z ); }
float average( const in vec3 v ) { return dot( v, vec3( 0.3333333 ) ); }
highp float rand( const in vec2 uv ) {
	const highp float a = 12.9898, b = 78.233, c = 43758.5453;
	highp float dt = dot( uv.xy, vec2( a,b ) ), sn = mod( dt, PI );
	return fract( sin( sn ) * c );
}
#ifdef HIGH_PRECISION
	float precisionSafeLength( vec3 v ) { return length( v ); }
#else
	float precisionSafeLength( vec3 v ) {
		float maxComponent = max3( abs( v ) );
		return length( v / maxComponent ) * maxComponent;
	}
#endif
struct IncidentLight {
	vec3 color;
	vec3 direction;
	bool visible;
};
struct ReflectedLight {
	vec3 directDiffuse;
	vec3 directSpecular;
	vec3 indirectDiffuse;
	vec3 indirectSpecular;
};
#ifdef USE_ALPHAHASH
	varying vec3 vPosition;
#endif
vec3 transformDirection( in vec3 dir, in mat4 matrix ) {
	return normalize( ( matrix * vec4( dir, 0.0 ) ).xyz );
}
vec3 inverseTransformDirection( in vec3 dir, in mat4 matrix ) {
	return normalize( ( vec4( dir, 0.0 ) * matrix ).xyz );
}
mat3 transposeMat3( const in mat3 m ) {
	mat3 tmp;
	tmp[ 0 ] = vec3( m[ 0 ].x, m[ 1 ].x, m[ 2 ].x );
	tmp[ 1 ] = vec3( m[ 0 ].y, m[ 1 ].y, m[ 2 ].y );
	tmp[ 2 ] = vec3( m[ 0 ].z, m[ 1 ].z, m[ 2 ].z );
	return tmp;
}
bool isPerspectiveMatrix( mat4 m ) {
	return m[ 2 ][ 3 ] == - 1.0;
}
vec2 equirectUv( in vec3 dir ) {
	float u = atan( dir.z, dir.x ) * RECIPROCAL_PI2 + 0.5;
	float v = asin( clamp( dir.y, - 1.0, 1.0 ) ) * RECIPROCAL_PI + 0.5;
	return vec2( u, v );
}
vec3 BRDF_Lambert( const in vec3 diffuseColor ) {
	return RECIPROCAL_PI * diffuseColor;
}
vec3 F_Schlick( const in vec3 f0, const in float f90, const in float dotVH ) {
	float fresnel = exp2( ( - 5.55473 * dotVH - 6.98316 ) * dotVH );
	return f0 * ( 1.0 - fresnel ) + ( f90 * fresnel );
}
float F_Schlick( const in float f0, const in float f90, const in float dotVH ) {
	float fresnel = exp2( ( - 5.55473 * dotVH - 6.98316 ) * dotVH );
	return f0 * ( 1.0 - fresnel ) + ( f90 * fresnel );
} // validated`,a_=`#ifdef ENVMAP_TYPE_CUBE_UV
	#define cubeUV_minMipLevel 4.0
	#define cubeUV_minTileSize 16.0
	float getFace( vec3 direction ) {
		vec3 absDirection = abs( direction );
		float face = - 1.0;
		if ( absDirection.x > absDirection.z ) {
			if ( absDirection.x > absDirection.y )
				face = direction.x > 0.0 ? 0.0 : 3.0;
			else
				face = direction.y > 0.0 ? 1.0 : 4.0;
		} else {
			if ( absDirection.z > absDirection.y )
				face = direction.z > 0.0 ? 2.0 : 5.0;
			else
				face = direction.y > 0.0 ? 1.0 : 4.0;
		}
		return face;
	}
	vec2 getUV( vec3 direction, float face ) {
		vec2 uv;
		if ( face == 0.0 ) {
			uv = vec2( direction.z, direction.y ) / abs( direction.x );
		} else if ( face == 1.0 ) {
			uv = vec2( - direction.x, - direction.z ) / abs( direction.y );
		} else if ( face == 2.0 ) {
			uv = vec2( - direction.x, direction.y ) / abs( direction.z );
		} else if ( face == 3.0 ) {
			uv = vec2( - direction.z, direction.y ) / abs( direction.x );
		} else if ( face == 4.0 ) {
			uv = vec2( - direction.x, direction.z ) / abs( direction.y );
		} else {
			uv = vec2( direction.x, direction.y ) / abs( direction.z );
		}
		return 0.5 * ( uv + 1.0 );
	}
	vec3 bilinearCubeUV( sampler2D envMap, vec3 direction, float mipInt ) {
		float face = getFace( direction );
		float filterInt = max( cubeUV_minMipLevel - mipInt, 0.0 );
		mipInt = max( mipInt, cubeUV_minMipLevel );
		float faceSize = exp2( mipInt );
		highp vec2 uv = getUV( direction, face ) * ( faceSize - 2.0 ) + 1.0;
		if ( face > 2.0 ) {
			uv.y += faceSize;
			face -= 3.0;
		}
		uv.x += face * faceSize;
		uv.x += filterInt * 3.0 * cubeUV_minTileSize;
		uv.y += 4.0 * ( exp2( CUBEUV_MAX_MIP ) - faceSize );
		uv.x *= CUBEUV_TEXEL_WIDTH;
		uv.y *= CUBEUV_TEXEL_HEIGHT;
		#ifdef texture2DGradEXT
			return texture2DGradEXT( envMap, uv, vec2( 0.0 ), vec2( 0.0 ) ).rgb;
		#else
			return texture2D( envMap, uv ).rgb;
		#endif
	}
	#define cubeUV_r0 1.0
	#define cubeUV_m0 - 2.0
	#define cubeUV_r1 0.8
	#define cubeUV_m1 - 1.0
	#define cubeUV_r4 0.4
	#define cubeUV_m4 2.0
	#define cubeUV_r5 0.305
	#define cubeUV_m5 3.0
	#define cubeUV_r6 0.21
	#define cubeUV_m6 4.0
	float roughnessToMip( float roughness ) {
		float mip = 0.0;
		if ( roughness >= cubeUV_r1 ) {
			mip = ( cubeUV_r0 - roughness ) * ( cubeUV_m1 - cubeUV_m0 ) / ( cubeUV_r0 - cubeUV_r1 ) + cubeUV_m0;
		} else if ( roughness >= cubeUV_r4 ) {
			mip = ( cubeUV_r1 - roughness ) * ( cubeUV_m4 - cubeUV_m1 ) / ( cubeUV_r1 - cubeUV_r4 ) + cubeUV_m1;
		} else if ( roughness >= cubeUV_r5 ) {
			mip = ( cubeUV_r4 - roughness ) * ( cubeUV_m5 - cubeUV_m4 ) / ( cubeUV_r4 - cubeUV_r5 ) + cubeUV_m4;
		} else if ( roughness >= cubeUV_r6 ) {
			mip = ( cubeUV_r5 - roughness ) * ( cubeUV_m6 - cubeUV_m5 ) / ( cubeUV_r5 - cubeUV_r6 ) + cubeUV_m5;
		} else {
			mip = - 2.0 * log2( 1.16 * roughness );		}
		return mip;
	}
	vec4 textureCubeUV( sampler2D envMap, vec3 sampleDir, float roughness ) {
		float mip = clamp( roughnessToMip( roughness ), cubeUV_m0, CUBEUV_MAX_MIP );
		float mipF = fract( mip );
		float mipInt = floor( mip );
		vec3 color0 = bilinearCubeUV( envMap, sampleDir, mipInt );
		if ( mipF == 0.0 ) {
			return vec4( color0, 1.0 );
		} else {
			vec3 color1 = bilinearCubeUV( envMap, sampleDir, mipInt + 1.0 );
			return vec4( mix( color0, color1, mipF ), 1.0 );
		}
	}
#endif`,c_=`vec3 transformedNormal = objectNormal;
#ifdef USE_TANGENT
	vec3 transformedTangent = objectTangent;
#endif
#ifdef USE_BATCHING
	mat3 bm = mat3( batchingMatrix );
	transformedNormal /= vec3( dot( bm[ 0 ], bm[ 0 ] ), dot( bm[ 1 ], bm[ 1 ] ), dot( bm[ 2 ], bm[ 2 ] ) );
	transformedNormal = bm * transformedNormal;
	#ifdef USE_TANGENT
		transformedTangent = bm * transformedTangent;
	#endif
#endif
#ifdef USE_INSTANCING
	mat3 im = mat3( instanceMatrix );
	transformedNormal /= vec3( dot( im[ 0 ], im[ 0 ] ), dot( im[ 1 ], im[ 1 ] ), dot( im[ 2 ], im[ 2 ] ) );
	transformedNormal = im * transformedNormal;
	#ifdef USE_TANGENT
		transformedTangent = im * transformedTangent;
	#endif
#endif
transformedNormal = normalMatrix * transformedNormal;
#ifdef FLIP_SIDED
	transformedNormal = - transformedNormal;
#endif
#ifdef USE_TANGENT
	transformedTangent = ( modelViewMatrix * vec4( transformedTangent, 0.0 ) ).xyz;
	#ifdef FLIP_SIDED
		transformedTangent = - transformedTangent;
	#endif
#endif`,l_=`#ifdef USE_DISPLACEMENTMAP
	uniform sampler2D displacementMap;
	uniform float displacementScale;
	uniform float displacementBias;
#endif`,u_=`#ifdef USE_DISPLACEMENTMAP
	transformed += normalize( objectNormal ) * ( texture2D( displacementMap, vDisplacementMapUv ).x * displacementScale + displacementBias );
#endif`,h_=`#ifdef USE_EMISSIVEMAP
	vec4 emissiveColor = texture2D( emissiveMap, vEmissiveMapUv );
	#ifdef DECODE_VIDEO_TEXTURE_EMISSIVE
		emissiveColor = sRGBTransferEOTF( emissiveColor );
	#endif
	totalEmissiveRadiance *= emissiveColor.rgb;
#endif`,d_=`#ifdef USE_EMISSIVEMAP
	uniform sampler2D emissiveMap;
#endif`,f_="gl_FragColor = linearToOutputTexel( gl_FragColor );",p_=`vec4 LinearTransferOETF( in vec4 value ) {
	return value;
}
vec4 sRGBTransferEOTF( in vec4 value ) {
	return vec4( mix( pow( value.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), value.rgb * 0.0773993808, vec3( lessThanEqual( value.rgb, vec3( 0.04045 ) ) ) ), value.a );
}
vec4 sRGBTransferOETF( in vec4 value ) {
	return vec4( mix( pow( value.rgb, vec3( 0.41666 ) ) * 1.055 - vec3( 0.055 ), value.rgb * 12.92, vec3( lessThanEqual( value.rgb, vec3( 0.0031308 ) ) ) ), value.a );
}`,m_=`#ifdef USE_ENVMAP
	#ifdef ENV_WORLDPOS
		vec3 cameraToFrag;
		if ( isOrthographic ) {
			cameraToFrag = normalize( vec3( - viewMatrix[ 0 ][ 2 ], - viewMatrix[ 1 ][ 2 ], - viewMatrix[ 2 ][ 2 ] ) );
		} else {
			cameraToFrag = normalize( vWorldPosition - cameraPosition );
		}
		vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
		#ifdef ENVMAP_MODE_REFLECTION
			vec3 reflectVec = reflect( cameraToFrag, worldNormal );
		#else
			vec3 reflectVec = refract( cameraToFrag, worldNormal, refractionRatio );
		#endif
	#else
		vec3 reflectVec = vReflect;
	#endif
	#ifdef ENVMAP_TYPE_CUBE
		vec4 envColor = textureCube( envMap, envMapRotation * vec3( flipEnvMap * reflectVec.x, reflectVec.yz ) );
	#else
		vec4 envColor = vec4( 0.0 );
	#endif
	#ifdef ENVMAP_BLENDING_MULTIPLY
		outgoingLight = mix( outgoingLight, outgoingLight * envColor.xyz, specularStrength * reflectivity );
	#elif defined( ENVMAP_BLENDING_MIX )
		outgoingLight = mix( outgoingLight, envColor.xyz, specularStrength * reflectivity );
	#elif defined( ENVMAP_BLENDING_ADD )
		outgoingLight += envColor.xyz * specularStrength * reflectivity;
	#endif
#endif`,g_=`#ifdef USE_ENVMAP
	uniform float envMapIntensity;
	uniform float flipEnvMap;
	uniform mat3 envMapRotation;
	#ifdef ENVMAP_TYPE_CUBE
		uniform samplerCube envMap;
	#else
		uniform sampler2D envMap;
	#endif
	
#endif`,__=`#ifdef USE_ENVMAP
	uniform float reflectivity;
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		varying vec3 vWorldPosition;
		uniform float refractionRatio;
	#else
		varying vec3 vReflect;
	#endif
#endif`,y_=`#ifdef USE_ENVMAP
	#if defined( USE_BUMPMAP ) || defined( USE_NORMALMAP ) || defined( PHONG ) || defined( LAMBERT )
		#define ENV_WORLDPOS
	#endif
	#ifdef ENV_WORLDPOS
		
		varying vec3 vWorldPosition;
	#else
		varying vec3 vReflect;
		uniform float refractionRatio;
	#endif
#endif`,v_=`#ifdef USE_ENVMAP
	#ifdef ENV_WORLDPOS
		vWorldPosition = worldPosition.xyz;
	#else
		vec3 cameraToVertex;
		if ( isOrthographic ) {
			cameraToVertex = normalize( vec3( - viewMatrix[ 0 ][ 2 ], - viewMatrix[ 1 ][ 2 ], - viewMatrix[ 2 ][ 2 ] ) );
		} else {
			cameraToVertex = normalize( worldPosition.xyz - cameraPosition );
		}
		vec3 worldNormal = inverseTransformDirection( transformedNormal, viewMatrix );
		#ifdef ENVMAP_MODE_REFLECTION
			vReflect = reflect( cameraToVertex, worldNormal );
		#else
			vReflect = refract( cameraToVertex, worldNormal, refractionRatio );
		#endif
	#endif
#endif`,x_=`#ifdef USE_FOG
	vFogDepth = - mvPosition.z;
#endif`,S_=`#ifdef USE_FOG
	varying float vFogDepth;
#endif`,M_=`#ifdef USE_FOG
	#ifdef FOG_EXP2
		float fogFactor = 1.0 - exp( - fogDensity * fogDensity * vFogDepth * vFogDepth );
	#else
		float fogFactor = smoothstep( fogNear, fogFar, vFogDepth );
	#endif
	gl_FragColor.rgb = mix( gl_FragColor.rgb, fogColor, fogFactor );
#endif`,b_=`#ifdef USE_FOG
	uniform vec3 fogColor;
	varying float vFogDepth;
	#ifdef FOG_EXP2
		uniform float fogDensity;
	#else
		uniform float fogNear;
		uniform float fogFar;
	#endif
#endif`,E_=`#ifdef USE_GRADIENTMAP
	uniform sampler2D gradientMap;
#endif
vec3 getGradientIrradiance( vec3 normal, vec3 lightDirection ) {
	float dotNL = dot( normal, lightDirection );
	vec2 coord = vec2( dotNL * 0.5 + 0.5, 0.0 );
	#ifdef USE_GRADIENTMAP
		return vec3( texture2D( gradientMap, coord ).r );
	#else
		vec2 fw = fwidth( coord ) * 0.5;
		return mix( vec3( 0.7 ), vec3( 1.0 ), smoothstep( 0.7 - fw.x, 0.7 + fw.x, coord.x ) );
	#endif
}`,T_=`#ifdef USE_LIGHTMAP
	uniform sampler2D lightMap;
	uniform float lightMapIntensity;
#endif`,A_=`LambertMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularStrength = specularStrength;`,C_=`varying vec3 vViewPosition;
struct LambertMaterial {
	vec3 diffuseColor;
	float specularStrength;
};
void RE_Direct_Lambert( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in LambertMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Lambert( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in LambertMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_Lambert
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Lambert`,R_=`uniform bool receiveShadow;
uniform vec3 ambientLightColor;
#if defined( USE_LIGHT_PROBES )
	uniform vec3 lightProbe[ 9 ];
#endif
vec3 shGetIrradianceAt( in vec3 normal, in vec3 shCoefficients[ 9 ] ) {
	float x = normal.x, y = normal.y, z = normal.z;
	vec3 result = shCoefficients[ 0 ] * 0.886227;
	result += shCoefficients[ 1 ] * 2.0 * 0.511664 * y;
	result += shCoefficients[ 2 ] * 2.0 * 0.511664 * z;
	result += shCoefficients[ 3 ] * 2.0 * 0.511664 * x;
	result += shCoefficients[ 4 ] * 2.0 * 0.429043 * x * y;
	result += shCoefficients[ 5 ] * 2.0 * 0.429043 * y * z;
	result += shCoefficients[ 6 ] * ( 0.743125 * z * z - 0.247708 );
	result += shCoefficients[ 7 ] * 2.0 * 0.429043 * x * z;
	result += shCoefficients[ 8 ] * 0.429043 * ( x * x - y * y );
	return result;
}
vec3 getLightProbeIrradiance( const in vec3 lightProbe[ 9 ], const in vec3 normal ) {
	vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
	vec3 irradiance = shGetIrradianceAt( worldNormal, lightProbe );
	return irradiance;
}
vec3 getAmbientLightIrradiance( const in vec3 ambientLightColor ) {
	vec3 irradiance = ambientLightColor;
	return irradiance;
}
float getDistanceAttenuation( const in float lightDistance, const in float cutoffDistance, const in float decayExponent ) {
	float distanceFalloff = 1.0 / max( pow( lightDistance, decayExponent ), 0.01 );
	if ( cutoffDistance > 0.0 ) {
		distanceFalloff *= pow2( saturate( 1.0 - pow4( lightDistance / cutoffDistance ) ) );
	}
	return distanceFalloff;
}
float getSpotAttenuation( const in float coneCosine, const in float penumbraCosine, const in float angleCosine ) {
	return smoothstep( coneCosine, penumbraCosine, angleCosine );
}
#if NUM_DIR_LIGHTS > 0
	struct DirectionalLight {
		vec3 direction;
		vec3 color;
	};
	uniform DirectionalLight directionalLights[ NUM_DIR_LIGHTS ];
	void getDirectionalLightInfo( const in DirectionalLight directionalLight, out IncidentLight light ) {
		light.color = directionalLight.color;
		light.direction = directionalLight.direction;
		light.visible = true;
	}
#endif
#if NUM_POINT_LIGHTS > 0
	struct PointLight {
		vec3 position;
		vec3 color;
		float distance;
		float decay;
	};
	uniform PointLight pointLights[ NUM_POINT_LIGHTS ];
	void getPointLightInfo( const in PointLight pointLight, const in vec3 geometryPosition, out IncidentLight light ) {
		vec3 lVector = pointLight.position - geometryPosition;
		light.direction = normalize( lVector );
		float lightDistance = length( lVector );
		light.color = pointLight.color;
		light.color *= getDistanceAttenuation( lightDistance, pointLight.distance, pointLight.decay );
		light.visible = ( light.color != vec3( 0.0 ) );
	}
#endif
#if NUM_SPOT_LIGHTS > 0
	struct SpotLight {
		vec3 position;
		vec3 direction;
		vec3 color;
		float distance;
		float decay;
		float coneCos;
		float penumbraCos;
	};
	uniform SpotLight spotLights[ NUM_SPOT_LIGHTS ];
	void getSpotLightInfo( const in SpotLight spotLight, const in vec3 geometryPosition, out IncidentLight light ) {
		vec3 lVector = spotLight.position - geometryPosition;
		light.direction = normalize( lVector );
		float angleCos = dot( light.direction, spotLight.direction );
		float spotAttenuation = getSpotAttenuation( spotLight.coneCos, spotLight.penumbraCos, angleCos );
		if ( spotAttenuation > 0.0 ) {
			float lightDistance = length( lVector );
			light.color = spotLight.color * spotAttenuation;
			light.color *= getDistanceAttenuation( lightDistance, spotLight.distance, spotLight.decay );
			light.visible = ( light.color != vec3( 0.0 ) );
		} else {
			light.color = vec3( 0.0 );
			light.visible = false;
		}
	}
#endif
#if NUM_RECT_AREA_LIGHTS > 0
	struct RectAreaLight {
		vec3 color;
		vec3 position;
		vec3 halfWidth;
		vec3 halfHeight;
	};
	uniform sampler2D ltc_1;	uniform sampler2D ltc_2;
	uniform RectAreaLight rectAreaLights[ NUM_RECT_AREA_LIGHTS ];
#endif
#if NUM_HEMI_LIGHTS > 0
	struct HemisphereLight {
		vec3 direction;
		vec3 skyColor;
		vec3 groundColor;
	};
	uniform HemisphereLight hemisphereLights[ NUM_HEMI_LIGHTS ];
	vec3 getHemisphereLightIrradiance( const in HemisphereLight hemiLight, const in vec3 normal ) {
		float dotNL = dot( normal, hemiLight.direction );
		float hemiDiffuseWeight = 0.5 * dotNL + 0.5;
		vec3 irradiance = mix( hemiLight.groundColor, hemiLight.skyColor, hemiDiffuseWeight );
		return irradiance;
	}
#endif`,w_=`#ifdef USE_ENVMAP
	vec3 getIBLIrradiance( const in vec3 normal ) {
		#ifdef ENVMAP_TYPE_CUBE_UV
			vec3 worldNormal = inverseTransformDirection( normal, viewMatrix );
			vec4 envMapColor = textureCubeUV( envMap, envMapRotation * worldNormal, 1.0 );
			return PI * envMapColor.rgb * envMapIntensity;
		#else
			return vec3( 0.0 );
		#endif
	}
	vec3 getIBLRadiance( const in vec3 viewDir, const in vec3 normal, const in float roughness ) {
		#ifdef ENVMAP_TYPE_CUBE_UV
			vec3 reflectVec = reflect( - viewDir, normal );
			reflectVec = normalize( mix( reflectVec, normal, roughness * roughness) );
			reflectVec = inverseTransformDirection( reflectVec, viewMatrix );
			vec4 envMapColor = textureCubeUV( envMap, envMapRotation * reflectVec, roughness );
			return envMapColor.rgb * envMapIntensity;
		#else
			return vec3( 0.0 );
		#endif
	}
	#ifdef USE_ANISOTROPY
		vec3 getIBLAnisotropyRadiance( const in vec3 viewDir, const in vec3 normal, const in float roughness, const in vec3 bitangent, const in float anisotropy ) {
			#ifdef ENVMAP_TYPE_CUBE_UV
				vec3 bentNormal = cross( bitangent, viewDir );
				bentNormal = normalize( cross( bentNormal, bitangent ) );
				bentNormal = normalize( mix( bentNormal, normal, pow2( pow2( 1.0 - anisotropy * ( 1.0 - roughness ) ) ) ) );
				return getIBLRadiance( viewDir, bentNormal, roughness );
			#else
				return vec3( 0.0 );
			#endif
		}
	#endif
#endif`,P_=`ToonMaterial material;
material.diffuseColor = diffuseColor.rgb;`,L_=`varying vec3 vViewPosition;
struct ToonMaterial {
	vec3 diffuseColor;
};
void RE_Direct_Toon( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in ToonMaterial material, inout ReflectedLight reflectedLight ) {
	vec3 irradiance = getGradientIrradiance( geometryNormal, directLight.direction ) * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Toon( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in ToonMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_Toon
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Toon`,I_=`BlinnPhongMaterial material;
material.diffuseColor = diffuseColor.rgb;
material.specularColor = specular;
material.specularShininess = shininess;
material.specularStrength = specularStrength;`,D_=`varying vec3 vViewPosition;
struct BlinnPhongMaterial {
	vec3 diffuseColor;
	vec3 specularColor;
	float specularShininess;
	float specularStrength;
};
void RE_Direct_BlinnPhong( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
	reflectedLight.directSpecular += irradiance * BRDF_BlinnPhong( directLight.direction, geometryViewDir, geometryNormal, material.specularColor, material.specularShininess ) * material.specularStrength;
}
void RE_IndirectDiffuse_BlinnPhong( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in BlinnPhongMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
#define RE_Direct				RE_Direct_BlinnPhong
#define RE_IndirectDiffuse		RE_IndirectDiffuse_BlinnPhong`,N_=`PhysicalMaterial material;
material.diffuseColor = diffuseColor.rgb * ( 1.0 - metalnessFactor );
vec3 dxy = max( abs( dFdx( nonPerturbedNormal ) ), abs( dFdy( nonPerturbedNormal ) ) );
float geometryRoughness = max( max( dxy.x, dxy.y ), dxy.z );
material.roughness = max( roughnessFactor, 0.0525 );material.roughness += geometryRoughness;
material.roughness = min( material.roughness, 1.0 );
#ifdef IOR
	material.ior = ior;
	#ifdef USE_SPECULAR
		float specularIntensityFactor = specularIntensity;
		vec3 specularColorFactor = specularColor;
		#ifdef USE_SPECULAR_COLORMAP
			specularColorFactor *= texture2D( specularColorMap, vSpecularColorMapUv ).rgb;
		#endif
		#ifdef USE_SPECULAR_INTENSITYMAP
			specularIntensityFactor *= texture2D( specularIntensityMap, vSpecularIntensityMapUv ).a;
		#endif
		material.specularF90 = mix( specularIntensityFactor, 1.0, metalnessFactor );
	#else
		float specularIntensityFactor = 1.0;
		vec3 specularColorFactor = vec3( 1.0 );
		material.specularF90 = 1.0;
	#endif
	material.specularColor = mix( min( pow2( ( material.ior - 1.0 ) / ( material.ior + 1.0 ) ) * specularColorFactor, vec3( 1.0 ) ) * specularIntensityFactor, diffuseColor.rgb, metalnessFactor );
#else
	material.specularColor = mix( vec3( 0.04 ), diffuseColor.rgb, metalnessFactor );
	material.specularF90 = 1.0;
#endif
#ifdef USE_CLEARCOAT
	material.clearcoat = clearcoat;
	material.clearcoatRoughness = clearcoatRoughness;
	material.clearcoatF0 = vec3( 0.04 );
	material.clearcoatF90 = 1.0;
	#ifdef USE_CLEARCOATMAP
		material.clearcoat *= texture2D( clearcoatMap, vClearcoatMapUv ).x;
	#endif
	#ifdef USE_CLEARCOAT_ROUGHNESSMAP
		material.clearcoatRoughness *= texture2D( clearcoatRoughnessMap, vClearcoatRoughnessMapUv ).y;
	#endif
	material.clearcoat = saturate( material.clearcoat );	material.clearcoatRoughness = max( material.clearcoatRoughness, 0.0525 );
	material.clearcoatRoughness += geometryRoughness;
	material.clearcoatRoughness = min( material.clearcoatRoughness, 1.0 );
#endif
#ifdef USE_DISPERSION
	material.dispersion = dispersion;
#endif
#ifdef USE_IRIDESCENCE
	material.iridescence = iridescence;
	material.iridescenceIOR = iridescenceIOR;
	#ifdef USE_IRIDESCENCEMAP
		material.iridescence *= texture2D( iridescenceMap, vIridescenceMapUv ).r;
	#endif
	#ifdef USE_IRIDESCENCE_THICKNESSMAP
		material.iridescenceThickness = (iridescenceThicknessMaximum - iridescenceThicknessMinimum) * texture2D( iridescenceThicknessMap, vIridescenceThicknessMapUv ).g + iridescenceThicknessMinimum;
	#else
		material.iridescenceThickness = iridescenceThicknessMaximum;
	#endif
#endif
#ifdef USE_SHEEN
	material.sheenColor = sheenColor;
	#ifdef USE_SHEEN_COLORMAP
		material.sheenColor *= texture2D( sheenColorMap, vSheenColorMapUv ).rgb;
	#endif
	material.sheenRoughness = clamp( sheenRoughness, 0.07, 1.0 );
	#ifdef USE_SHEEN_ROUGHNESSMAP
		material.sheenRoughness *= texture2D( sheenRoughnessMap, vSheenRoughnessMapUv ).a;
	#endif
#endif
#ifdef USE_ANISOTROPY
	#ifdef USE_ANISOTROPYMAP
		mat2 anisotropyMat = mat2( anisotropyVector.x, anisotropyVector.y, - anisotropyVector.y, anisotropyVector.x );
		vec3 anisotropyPolar = texture2D( anisotropyMap, vAnisotropyMapUv ).rgb;
		vec2 anisotropyV = anisotropyMat * normalize( 2.0 * anisotropyPolar.rg - vec2( 1.0 ) ) * anisotropyPolar.b;
	#else
		vec2 anisotropyV = anisotropyVector;
	#endif
	material.anisotropy = length( anisotropyV );
	if( material.anisotropy == 0.0 ) {
		anisotropyV = vec2( 1.0, 0.0 );
	} else {
		anisotropyV /= material.anisotropy;
		material.anisotropy = saturate( material.anisotropy );
	}
	material.alphaT = mix( pow2( material.roughness ), 1.0, pow2( material.anisotropy ) );
	material.anisotropyT = tbn[ 0 ] * anisotropyV.x + tbn[ 1 ] * anisotropyV.y;
	material.anisotropyB = tbn[ 1 ] * anisotropyV.x - tbn[ 0 ] * anisotropyV.y;
#endif`,U_=`struct PhysicalMaterial {
	vec3 diffuseColor;
	float roughness;
	vec3 specularColor;
	float specularF90;
	float dispersion;
	#ifdef USE_CLEARCOAT
		float clearcoat;
		float clearcoatRoughness;
		vec3 clearcoatF0;
		float clearcoatF90;
	#endif
	#ifdef USE_IRIDESCENCE
		float iridescence;
		float iridescenceIOR;
		float iridescenceThickness;
		vec3 iridescenceFresnel;
		vec3 iridescenceF0;
	#endif
	#ifdef USE_SHEEN
		vec3 sheenColor;
		float sheenRoughness;
	#endif
	#ifdef IOR
		float ior;
	#endif
	#ifdef USE_TRANSMISSION
		float transmission;
		float transmissionAlpha;
		float thickness;
		float attenuationDistance;
		vec3 attenuationColor;
	#endif
	#ifdef USE_ANISOTROPY
		float anisotropy;
		float alphaT;
		vec3 anisotropyT;
		vec3 anisotropyB;
	#endif
};
vec3 clearcoatSpecularDirect = vec3( 0.0 );
vec3 clearcoatSpecularIndirect = vec3( 0.0 );
vec3 sheenSpecularDirect = vec3( 0.0 );
vec3 sheenSpecularIndirect = vec3(0.0 );
vec3 Schlick_to_F0( const in vec3 f, const in float f90, const in float dotVH ) {
    float x = clamp( 1.0 - dotVH, 0.0, 1.0 );
    float x2 = x * x;
    float x5 = clamp( x * x2 * x2, 0.0, 0.9999 );
    return ( f - vec3( f90 ) * x5 ) / ( 1.0 - x5 );
}
float V_GGX_SmithCorrelated( const in float alpha, const in float dotNL, const in float dotNV ) {
	float a2 = pow2( alpha );
	float gv = dotNL * sqrt( a2 + ( 1.0 - a2 ) * pow2( dotNV ) );
	float gl = dotNV * sqrt( a2 + ( 1.0 - a2 ) * pow2( dotNL ) );
	return 0.5 / max( gv + gl, EPSILON );
}
float D_GGX( const in float alpha, const in float dotNH ) {
	float a2 = pow2( alpha );
	float denom = pow2( dotNH ) * ( a2 - 1.0 ) + 1.0;
	return RECIPROCAL_PI * a2 / pow2( denom );
}
#ifdef USE_ANISOTROPY
	float V_GGX_SmithCorrelated_Anisotropic( const in float alphaT, const in float alphaB, const in float dotTV, const in float dotBV, const in float dotTL, const in float dotBL, const in float dotNV, const in float dotNL ) {
		float gv = dotNL * length( vec3( alphaT * dotTV, alphaB * dotBV, dotNV ) );
		float gl = dotNV * length( vec3( alphaT * dotTL, alphaB * dotBL, dotNL ) );
		float v = 0.5 / ( gv + gl );
		return saturate(v);
	}
	float D_GGX_Anisotropic( const in float alphaT, const in float alphaB, const in float dotNH, const in float dotTH, const in float dotBH ) {
		float a2 = alphaT * alphaB;
		highp vec3 v = vec3( alphaB * dotTH, alphaT * dotBH, a2 * dotNH );
		highp float v2 = dot( v, v );
		float w2 = a2 / v2;
		return RECIPROCAL_PI * a2 * pow2 ( w2 );
	}
#endif
#ifdef USE_CLEARCOAT
	vec3 BRDF_GGX_Clearcoat( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in PhysicalMaterial material) {
		vec3 f0 = material.clearcoatF0;
		float f90 = material.clearcoatF90;
		float roughness = material.clearcoatRoughness;
		float alpha = pow2( roughness );
		vec3 halfDir = normalize( lightDir + viewDir );
		float dotNL = saturate( dot( normal, lightDir ) );
		float dotNV = saturate( dot( normal, viewDir ) );
		float dotNH = saturate( dot( normal, halfDir ) );
		float dotVH = saturate( dot( viewDir, halfDir ) );
		vec3 F = F_Schlick( f0, f90, dotVH );
		float V = V_GGX_SmithCorrelated( alpha, dotNL, dotNV );
		float D = D_GGX( alpha, dotNH );
		return F * ( V * D );
	}
#endif
vec3 BRDF_GGX( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, const in PhysicalMaterial material ) {
	vec3 f0 = material.specularColor;
	float f90 = material.specularF90;
	float roughness = material.roughness;
	float alpha = pow2( roughness );
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNL = saturate( dot( normal, lightDir ) );
	float dotNV = saturate( dot( normal, viewDir ) );
	float dotNH = saturate( dot( normal, halfDir ) );
	float dotVH = saturate( dot( viewDir, halfDir ) );
	vec3 F = F_Schlick( f0, f90, dotVH );
	#ifdef USE_IRIDESCENCE
		F = mix( F, material.iridescenceFresnel, material.iridescence );
	#endif
	#ifdef USE_ANISOTROPY
		float dotTL = dot( material.anisotropyT, lightDir );
		float dotTV = dot( material.anisotropyT, viewDir );
		float dotTH = dot( material.anisotropyT, halfDir );
		float dotBL = dot( material.anisotropyB, lightDir );
		float dotBV = dot( material.anisotropyB, viewDir );
		float dotBH = dot( material.anisotropyB, halfDir );
		float V = V_GGX_SmithCorrelated_Anisotropic( material.alphaT, alpha, dotTV, dotBV, dotTL, dotBL, dotNV, dotNL );
		float D = D_GGX_Anisotropic( material.alphaT, alpha, dotNH, dotTH, dotBH );
	#else
		float V = V_GGX_SmithCorrelated( alpha, dotNL, dotNV );
		float D = D_GGX( alpha, dotNH );
	#endif
	return F * ( V * D );
}
vec2 LTC_Uv( const in vec3 N, const in vec3 V, const in float roughness ) {
	const float LUT_SIZE = 64.0;
	const float LUT_SCALE = ( LUT_SIZE - 1.0 ) / LUT_SIZE;
	const float LUT_BIAS = 0.5 / LUT_SIZE;
	float dotNV = saturate( dot( N, V ) );
	vec2 uv = vec2( roughness, sqrt( 1.0 - dotNV ) );
	uv = uv * LUT_SCALE + LUT_BIAS;
	return uv;
}
float LTC_ClippedSphereFormFactor( const in vec3 f ) {
	float l = length( f );
	return max( ( l * l + f.z ) / ( l + 1.0 ), 0.0 );
}
vec3 LTC_EdgeVectorFormFactor( const in vec3 v1, const in vec3 v2 ) {
	float x = dot( v1, v2 );
	float y = abs( x );
	float a = 0.8543985 + ( 0.4965155 + 0.0145206 * y ) * y;
	float b = 3.4175940 + ( 4.1616724 + y ) * y;
	float v = a / b;
	float theta_sintheta = ( x > 0.0 ) ? v : 0.5 * inversesqrt( max( 1.0 - x * x, 1e-7 ) ) - v;
	return cross( v1, v2 ) * theta_sintheta;
}
vec3 LTC_Evaluate( const in vec3 N, const in vec3 V, const in vec3 P, const in mat3 mInv, const in vec3 rectCoords[ 4 ] ) {
	vec3 v1 = rectCoords[ 1 ] - rectCoords[ 0 ];
	vec3 v2 = rectCoords[ 3 ] - rectCoords[ 0 ];
	vec3 lightNormal = cross( v1, v2 );
	if( dot( lightNormal, P - rectCoords[ 0 ] ) < 0.0 ) return vec3( 0.0 );
	vec3 T1, T2;
	T1 = normalize( V - N * dot( V, N ) );
	T2 = - cross( N, T1 );
	mat3 mat = mInv * transposeMat3( mat3( T1, T2, N ) );
	vec3 coords[ 4 ];
	coords[ 0 ] = mat * ( rectCoords[ 0 ] - P );
	coords[ 1 ] = mat * ( rectCoords[ 1 ] - P );
	coords[ 2 ] = mat * ( rectCoords[ 2 ] - P );
	coords[ 3 ] = mat * ( rectCoords[ 3 ] - P );
	coords[ 0 ] = normalize( coords[ 0 ] );
	coords[ 1 ] = normalize( coords[ 1 ] );
	coords[ 2 ] = normalize( coords[ 2 ] );
	coords[ 3 ] = normalize( coords[ 3 ] );
	vec3 vectorFormFactor = vec3( 0.0 );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 0 ], coords[ 1 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 1 ], coords[ 2 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 2 ], coords[ 3 ] );
	vectorFormFactor += LTC_EdgeVectorFormFactor( coords[ 3 ], coords[ 0 ] );
	float result = LTC_ClippedSphereFormFactor( vectorFormFactor );
	return vec3( result );
}
#if defined( USE_SHEEN )
float D_Charlie( float roughness, float dotNH ) {
	float alpha = pow2( roughness );
	float invAlpha = 1.0 / alpha;
	float cos2h = dotNH * dotNH;
	float sin2h = max( 1.0 - cos2h, 0.0078125 );
	return ( 2.0 + invAlpha ) * pow( sin2h, invAlpha * 0.5 ) / ( 2.0 * PI );
}
float V_Neubelt( float dotNV, float dotNL ) {
	return saturate( 1.0 / ( 4.0 * ( dotNL + dotNV - dotNL * dotNV ) ) );
}
vec3 BRDF_Sheen( const in vec3 lightDir, const in vec3 viewDir, const in vec3 normal, vec3 sheenColor, const in float sheenRoughness ) {
	vec3 halfDir = normalize( lightDir + viewDir );
	float dotNL = saturate( dot( normal, lightDir ) );
	float dotNV = saturate( dot( normal, viewDir ) );
	float dotNH = saturate( dot( normal, halfDir ) );
	float D = D_Charlie( sheenRoughness, dotNH );
	float V = V_Neubelt( dotNV, dotNL );
	return sheenColor * ( D * V );
}
#endif
float IBLSheenBRDF( const in vec3 normal, const in vec3 viewDir, const in float roughness ) {
	float dotNV = saturate( dot( normal, viewDir ) );
	float r2 = roughness * roughness;
	float a = roughness < 0.25 ? -339.2 * r2 + 161.4 * roughness - 25.9 : -8.48 * r2 + 14.3 * roughness - 9.95;
	float b = roughness < 0.25 ? 44.0 * r2 - 23.7 * roughness + 3.26 : 1.97 * r2 - 3.27 * roughness + 0.72;
	float DG = exp( a * dotNV + b ) + ( roughness < 0.25 ? 0.0 : 0.1 * ( roughness - 0.25 ) );
	return saturate( DG * RECIPROCAL_PI );
}
vec2 DFGApprox( const in vec3 normal, const in vec3 viewDir, const in float roughness ) {
	float dotNV = saturate( dot( normal, viewDir ) );
	const vec4 c0 = vec4( - 1, - 0.0275, - 0.572, 0.022 );
	const vec4 c1 = vec4( 1, 0.0425, 1.04, - 0.04 );
	vec4 r = roughness * c0 + c1;
	float a004 = min( r.x * r.x, exp2( - 9.28 * dotNV ) ) * r.x + r.y;
	vec2 fab = vec2( - 1.04, 1.04 ) * a004 + r.zw;
	return fab;
}
vec3 EnvironmentBRDF( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float roughness ) {
	vec2 fab = DFGApprox( normal, viewDir, roughness );
	return specularColor * fab.x + specularF90 * fab.y;
}
#ifdef USE_IRIDESCENCE
void computeMultiscatteringIridescence( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float iridescence, const in vec3 iridescenceF0, const in float roughness, inout vec3 singleScatter, inout vec3 multiScatter ) {
#else
void computeMultiscattering( const in vec3 normal, const in vec3 viewDir, const in vec3 specularColor, const in float specularF90, const in float roughness, inout vec3 singleScatter, inout vec3 multiScatter ) {
#endif
	vec2 fab = DFGApprox( normal, viewDir, roughness );
	#ifdef USE_IRIDESCENCE
		vec3 Fr = mix( specularColor, iridescenceF0, iridescence );
	#else
		vec3 Fr = specularColor;
	#endif
	vec3 FssEss = Fr * fab.x + specularF90 * fab.y;
	float Ess = fab.x + fab.y;
	float Ems = 1.0 - Ess;
	vec3 Favg = Fr + ( 1.0 - Fr ) * 0.047619;	vec3 Fms = FssEss * Favg / ( 1.0 - Ems * Favg );
	singleScatter += FssEss;
	multiScatter += Fms * Ems;
}
#if NUM_RECT_AREA_LIGHTS > 0
	void RE_Direct_RectArea_Physical( const in RectAreaLight rectAreaLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
		vec3 normal = geometryNormal;
		vec3 viewDir = geometryViewDir;
		vec3 position = geometryPosition;
		vec3 lightPos = rectAreaLight.position;
		vec3 halfWidth = rectAreaLight.halfWidth;
		vec3 halfHeight = rectAreaLight.halfHeight;
		vec3 lightColor = rectAreaLight.color;
		float roughness = material.roughness;
		vec3 rectCoords[ 4 ];
		rectCoords[ 0 ] = lightPos + halfWidth - halfHeight;		rectCoords[ 1 ] = lightPos - halfWidth - halfHeight;
		rectCoords[ 2 ] = lightPos - halfWidth + halfHeight;
		rectCoords[ 3 ] = lightPos + halfWidth + halfHeight;
		vec2 uv = LTC_Uv( normal, viewDir, roughness );
		vec4 t1 = texture2D( ltc_1, uv );
		vec4 t2 = texture2D( ltc_2, uv );
		mat3 mInv = mat3(
			vec3( t1.x, 0, t1.y ),
			vec3(    0, 1,    0 ),
			vec3( t1.z, 0, t1.w )
		);
		vec3 fresnel = ( material.specularColor * t2.x + ( vec3( 1.0 ) - material.specularColor ) * t2.y );
		reflectedLight.directSpecular += lightColor * fresnel * LTC_Evaluate( normal, viewDir, position, mInv, rectCoords );
		reflectedLight.directDiffuse += lightColor * material.diffuseColor * LTC_Evaluate( normal, viewDir, position, mat3( 1.0 ), rectCoords );
	}
#endif
void RE_Direct_Physical( const in IncidentLight directLight, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
	float dotNL = saturate( dot( geometryNormal, directLight.direction ) );
	vec3 irradiance = dotNL * directLight.color;
	#ifdef USE_CLEARCOAT
		float dotNLcc = saturate( dot( geometryClearcoatNormal, directLight.direction ) );
		vec3 ccIrradiance = dotNLcc * directLight.color;
		clearcoatSpecularDirect += ccIrradiance * BRDF_GGX_Clearcoat( directLight.direction, geometryViewDir, geometryClearcoatNormal, material );
	#endif
	#ifdef USE_SHEEN
		sheenSpecularDirect += irradiance * BRDF_Sheen( directLight.direction, geometryViewDir, geometryNormal, material.sheenColor, material.sheenRoughness );
	#endif
	reflectedLight.directSpecular += irradiance * BRDF_GGX( directLight.direction, geometryViewDir, geometryNormal, material );
	reflectedLight.directDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectDiffuse_Physical( const in vec3 irradiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight ) {
	reflectedLight.indirectDiffuse += irradiance * BRDF_Lambert( material.diffuseColor );
}
void RE_IndirectSpecular_Physical( const in vec3 radiance, const in vec3 irradiance, const in vec3 clearcoatRadiance, const in vec3 geometryPosition, const in vec3 geometryNormal, const in vec3 geometryViewDir, const in vec3 geometryClearcoatNormal, const in PhysicalMaterial material, inout ReflectedLight reflectedLight) {
	#ifdef USE_CLEARCOAT
		clearcoatSpecularIndirect += clearcoatRadiance * EnvironmentBRDF( geometryClearcoatNormal, geometryViewDir, material.clearcoatF0, material.clearcoatF90, material.clearcoatRoughness );
	#endif
	#ifdef USE_SHEEN
		sheenSpecularIndirect += irradiance * material.sheenColor * IBLSheenBRDF( geometryNormal, geometryViewDir, material.sheenRoughness );
	#endif
	vec3 singleScattering = vec3( 0.0 );
	vec3 multiScattering = vec3( 0.0 );
	vec3 cosineWeightedIrradiance = irradiance * RECIPROCAL_PI;
	#ifdef USE_IRIDESCENCE
		computeMultiscatteringIridescence( geometryNormal, geometryViewDir, material.specularColor, material.specularF90, material.iridescence, material.iridescenceFresnel, material.roughness, singleScattering, multiScattering );
	#else
		computeMultiscattering( geometryNormal, geometryViewDir, material.specularColor, material.specularF90, material.roughness, singleScattering, multiScattering );
	#endif
	vec3 totalScattering = singleScattering + multiScattering;
	vec3 diffuse = material.diffuseColor * ( 1.0 - max( max( totalScattering.r, totalScattering.g ), totalScattering.b ) );
	reflectedLight.indirectSpecular += radiance * singleScattering;
	reflectedLight.indirectSpecular += multiScattering * cosineWeightedIrradiance;
	reflectedLight.indirectDiffuse += diffuse * cosineWeightedIrradiance;
}
#define RE_Direct				RE_Direct_Physical
#define RE_Direct_RectArea		RE_Direct_RectArea_Physical
#define RE_IndirectDiffuse		RE_IndirectDiffuse_Physical
#define RE_IndirectSpecular		RE_IndirectSpecular_Physical
float computeSpecularOcclusion( const in float dotNV, const in float ambientOcclusion, const in float roughness ) {
	return saturate( pow( dotNV + ambientOcclusion, exp2( - 16.0 * roughness - 1.0 ) ) - 1.0 + ambientOcclusion );
}`,F_=`
vec3 geometryPosition = - vViewPosition;
vec3 geometryNormal = normal;
vec3 geometryViewDir = ( isOrthographic ) ? vec3( 0, 0, 1 ) : normalize( vViewPosition );
vec3 geometryClearcoatNormal = vec3( 0.0 );
#ifdef USE_CLEARCOAT
	geometryClearcoatNormal = clearcoatNormal;
#endif
#ifdef USE_IRIDESCENCE
	float dotNVi = saturate( dot( normal, geometryViewDir ) );
	if ( material.iridescenceThickness == 0.0 ) {
		material.iridescence = 0.0;
	} else {
		material.iridescence = saturate( material.iridescence );
	}
	if ( material.iridescence > 0.0 ) {
		material.iridescenceFresnel = evalIridescence( 1.0, material.iridescenceIOR, dotNVi, material.iridescenceThickness, material.specularColor );
		material.iridescenceF0 = Schlick_to_F0( material.iridescenceFresnel, 1.0, dotNVi );
	}
#endif
IncidentLight directLight;
#if ( NUM_POINT_LIGHTS > 0 ) && defined( RE_Direct )
	PointLight pointLight;
	#if defined( USE_SHADOWMAP ) && NUM_POINT_LIGHT_SHADOWS > 0
	PointLightShadow pointLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_POINT_LIGHTS; i ++ ) {
		pointLight = pointLights[ i ];
		getPointLightInfo( pointLight, geometryPosition, directLight );
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_POINT_LIGHT_SHADOWS )
		pointLightShadow = pointLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getPointShadow( pointShadowMap[ i ], pointLightShadow.shadowMapSize, pointLightShadow.shadowIntensity, pointLightShadow.shadowBias, pointLightShadow.shadowRadius, vPointShadowCoord[ i ], pointLightShadow.shadowCameraNear, pointLightShadow.shadowCameraFar ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_SPOT_LIGHTS > 0 ) && defined( RE_Direct )
	SpotLight spotLight;
	vec4 spotColor;
	vec3 spotLightCoord;
	bool inSpotLightMap;
	#if defined( USE_SHADOWMAP ) && NUM_SPOT_LIGHT_SHADOWS > 0
	SpotLightShadow spotLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHTS; i ++ ) {
		spotLight = spotLights[ i ];
		getSpotLightInfo( spotLight, geometryPosition, directLight );
		#if ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS )
		#define SPOT_LIGHT_MAP_INDEX UNROLLED_LOOP_INDEX
		#elif ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
		#define SPOT_LIGHT_MAP_INDEX NUM_SPOT_LIGHT_MAPS
		#else
		#define SPOT_LIGHT_MAP_INDEX ( UNROLLED_LOOP_INDEX - NUM_SPOT_LIGHT_SHADOWS + NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS )
		#endif
		#if ( SPOT_LIGHT_MAP_INDEX < NUM_SPOT_LIGHT_MAPS )
			spotLightCoord = vSpotLightCoord[ i ].xyz / vSpotLightCoord[ i ].w;
			inSpotLightMap = all( lessThan( abs( spotLightCoord * 2. - 1. ), vec3( 1.0 ) ) );
			spotColor = texture2D( spotLightMap[ SPOT_LIGHT_MAP_INDEX ], spotLightCoord.xy );
			directLight.color = inSpotLightMap ? directLight.color * spotColor.rgb : directLight.color;
		#endif
		#undef SPOT_LIGHT_MAP_INDEX
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
		spotLightShadow = spotLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getShadow( spotShadowMap[ i ], spotLightShadow.shadowMapSize, spotLightShadow.shadowIntensity, spotLightShadow.shadowBias, spotLightShadow.shadowRadius, vSpotLightCoord[ i ] ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_DIR_LIGHTS > 0 ) && defined( RE_Direct )
	DirectionalLight directionalLight;
	#if defined( USE_SHADOWMAP ) && NUM_DIR_LIGHT_SHADOWS > 0
	DirectionalLightShadow directionalLightShadow;
	#endif
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_DIR_LIGHTS; i ++ ) {
		directionalLight = directionalLights[ i ];
		getDirectionalLightInfo( directionalLight, directLight );
		#if defined( USE_SHADOWMAP ) && ( UNROLLED_LOOP_INDEX < NUM_DIR_LIGHT_SHADOWS )
		directionalLightShadow = directionalLightShadows[ i ];
		directLight.color *= ( directLight.visible && receiveShadow ) ? getShadow( directionalShadowMap[ i ], directionalLightShadow.shadowMapSize, directionalLightShadow.shadowIntensity, directionalLightShadow.shadowBias, directionalLightShadow.shadowRadius, vDirectionalShadowCoord[ i ] ) : 1.0;
		#endif
		RE_Direct( directLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if ( NUM_RECT_AREA_LIGHTS > 0 ) && defined( RE_Direct_RectArea )
	RectAreaLight rectAreaLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_RECT_AREA_LIGHTS; i ++ ) {
		rectAreaLight = rectAreaLights[ i ];
		RE_Direct_RectArea( rectAreaLight, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
	}
	#pragma unroll_loop_end
#endif
#if defined( RE_IndirectDiffuse )
	vec3 iblIrradiance = vec3( 0.0 );
	vec3 irradiance = getAmbientLightIrradiance( ambientLightColor );
	#if defined( USE_LIGHT_PROBES )
		irradiance += getLightProbeIrradiance( lightProbe, geometryNormal );
	#endif
	#if ( NUM_HEMI_LIGHTS > 0 )
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_HEMI_LIGHTS; i ++ ) {
			irradiance += getHemisphereLightIrradiance( hemisphereLights[ i ], geometryNormal );
		}
		#pragma unroll_loop_end
	#endif
#endif
#if defined( RE_IndirectSpecular )
	vec3 radiance = vec3( 0.0 );
	vec3 clearcoatRadiance = vec3( 0.0 );
#endif`,O_=`#if defined( RE_IndirectDiffuse )
	#ifdef USE_LIGHTMAP
		vec4 lightMapTexel = texture2D( lightMap, vLightMapUv );
		vec3 lightMapIrradiance = lightMapTexel.rgb * lightMapIntensity;
		irradiance += lightMapIrradiance;
	#endif
	#if defined( USE_ENVMAP ) && defined( STANDARD ) && defined( ENVMAP_TYPE_CUBE_UV )
		iblIrradiance += getIBLIrradiance( geometryNormal );
	#endif
#endif
#if defined( USE_ENVMAP ) && defined( RE_IndirectSpecular )
	#ifdef USE_ANISOTROPY
		radiance += getIBLAnisotropyRadiance( geometryViewDir, geometryNormal, material.roughness, material.anisotropyB, material.anisotropy );
	#else
		radiance += getIBLRadiance( geometryViewDir, geometryNormal, material.roughness );
	#endif
	#ifdef USE_CLEARCOAT
		clearcoatRadiance += getIBLRadiance( geometryViewDir, geometryClearcoatNormal, material.clearcoatRoughness );
	#endif
#endif`,B_=`#if defined( RE_IndirectDiffuse )
	RE_IndirectDiffuse( irradiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif
#if defined( RE_IndirectSpecular )
	RE_IndirectSpecular( radiance, iblIrradiance, clearcoatRadiance, geometryPosition, geometryNormal, geometryViewDir, geometryClearcoatNormal, material, reflectedLight );
#endif`,k_=`#if defined( USE_LOGDEPTHBUF )
	gl_FragDepth = vIsPerspective == 0.0 ? gl_FragCoord.z : log2( vFragDepth ) * logDepthBufFC * 0.5;
#endif`,z_=`#if defined( USE_LOGDEPTHBUF )
	uniform float logDepthBufFC;
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,H_=`#ifdef USE_LOGDEPTHBUF
	varying float vFragDepth;
	varying float vIsPerspective;
#endif`,G_=`#ifdef USE_LOGDEPTHBUF
	vFragDepth = 1.0 + gl_Position.w;
	vIsPerspective = float( isPerspectiveMatrix( projectionMatrix ) );
#endif`,V_=`#ifdef USE_MAP
	vec4 sampledDiffuseColor = texture2D( map, vMapUv );
	#ifdef DECODE_VIDEO_TEXTURE
		sampledDiffuseColor = sRGBTransferEOTF( sampledDiffuseColor );
	#endif
	diffuseColor *= sampledDiffuseColor;
#endif`,W_=`#ifdef USE_MAP
	uniform sampler2D map;
#endif`,X_=`#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
	#if defined( USE_POINTS_UV )
		vec2 uv = vUv;
	#else
		vec2 uv = ( uvTransform * vec3( gl_PointCoord.x, 1.0 - gl_PointCoord.y, 1 ) ).xy;
	#endif
#endif
#ifdef USE_MAP
	diffuseColor *= texture2D( map, uv );
#endif
#ifdef USE_ALPHAMAP
	diffuseColor.a *= texture2D( alphaMap, uv ).g;
#endif`,q_=`#if defined( USE_POINTS_UV )
	varying vec2 vUv;
#else
	#if defined( USE_MAP ) || defined( USE_ALPHAMAP )
		uniform mat3 uvTransform;
	#endif
#endif
#ifdef USE_MAP
	uniform sampler2D map;
#endif
#ifdef USE_ALPHAMAP
	uniform sampler2D alphaMap;
#endif`,Y_=`float metalnessFactor = metalness;
#ifdef USE_METALNESSMAP
	vec4 texelMetalness = texture2D( metalnessMap, vMetalnessMapUv );
	metalnessFactor *= texelMetalness.b;
#endif`,$_=`#ifdef USE_METALNESSMAP
	uniform sampler2D metalnessMap;
#endif`,j_=`#ifdef USE_INSTANCING_MORPH
	float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	float morphTargetBaseInfluence = texelFetch( morphTexture, ivec2( 0, gl_InstanceID ), 0 ).r;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		morphTargetInfluences[i] =  texelFetch( morphTexture, ivec2( i + 1, gl_InstanceID ), 0 ).r;
	}
#endif`,Z_=`#if defined( USE_MORPHCOLORS )
	vColor *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		#if defined( USE_COLOR_ALPHA )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ) * morphTargetInfluences[ i ];
		#elif defined( USE_COLOR )
			if ( morphTargetInfluences[ i ] != 0.0 ) vColor += getMorph( gl_VertexID, i, 2 ).rgb * morphTargetInfluences[ i ];
		#endif
	}
#endif`,K_=`#ifdef USE_MORPHNORMALS
	objectNormal *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) objectNormal += getMorph( gl_VertexID, i, 1 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,J_=`#ifdef USE_MORPHTARGETS
	#ifndef USE_INSTANCING_MORPH
		uniform float morphTargetBaseInfluence;
		uniform float morphTargetInfluences[ MORPHTARGETS_COUNT ];
	#endif
	uniform sampler2DArray morphTargetsTexture;
	uniform ivec2 morphTargetsTextureSize;
	vec4 getMorph( const in int vertexIndex, const in int morphTargetIndex, const in int offset ) {
		int texelIndex = vertexIndex * MORPHTARGETS_TEXTURE_STRIDE + offset;
		int y = texelIndex / morphTargetsTextureSize.x;
		int x = texelIndex - y * morphTargetsTextureSize.x;
		ivec3 morphUV = ivec3( x, y, morphTargetIndex );
		return texelFetch( morphTargetsTexture, morphUV, 0 );
	}
#endif`,Q_=`#ifdef USE_MORPHTARGETS
	transformed *= morphTargetBaseInfluence;
	for ( int i = 0; i < MORPHTARGETS_COUNT; i ++ ) {
		if ( morphTargetInfluences[ i ] != 0.0 ) transformed += getMorph( gl_VertexID, i, 0 ).xyz * morphTargetInfluences[ i ];
	}
#endif`,e0=`float faceDirection = gl_FrontFacing ? 1.0 : - 1.0;
#ifdef FLAT_SHADED
	vec3 fdx = dFdx( vViewPosition );
	vec3 fdy = dFdy( vViewPosition );
	vec3 normal = normalize( cross( fdx, fdy ) );
#else
	vec3 normal = normalize( vNormal );
	#ifdef DOUBLE_SIDED
		normal *= faceDirection;
	#endif
#endif
#if defined( USE_NORMALMAP_TANGENTSPACE ) || defined( USE_CLEARCOAT_NORMALMAP ) || defined( USE_ANISOTROPY )
	#ifdef USE_TANGENT
		mat3 tbn = mat3( normalize( vTangent ), normalize( vBitangent ), normal );
	#else
		mat3 tbn = getTangentFrame( - vViewPosition, normal,
		#if defined( USE_NORMALMAP )
			vNormalMapUv
		#elif defined( USE_CLEARCOAT_NORMALMAP )
			vClearcoatNormalMapUv
		#else
			vUv
		#endif
		);
	#endif
	#if defined( DOUBLE_SIDED ) && ! defined( FLAT_SHADED )
		tbn[0] *= faceDirection;
		tbn[1] *= faceDirection;
	#endif
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	#ifdef USE_TANGENT
		mat3 tbn2 = mat3( normalize( vTangent ), normalize( vBitangent ), normal );
	#else
		mat3 tbn2 = getTangentFrame( - vViewPosition, normal, vClearcoatNormalMapUv );
	#endif
	#if defined( DOUBLE_SIDED ) && ! defined( FLAT_SHADED )
		tbn2[0] *= faceDirection;
		tbn2[1] *= faceDirection;
	#endif
#endif
vec3 nonPerturbedNormal = normal;`,t0=`#ifdef USE_NORMALMAP_OBJECTSPACE
	normal = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;
	#ifdef FLIP_SIDED
		normal = - normal;
	#endif
	#ifdef DOUBLE_SIDED
		normal = normal * faceDirection;
	#endif
	normal = normalize( normalMatrix * normal );
#elif defined( USE_NORMALMAP_TANGENTSPACE )
	vec3 mapN = texture2D( normalMap, vNormalMapUv ).xyz * 2.0 - 1.0;
	mapN.xy *= normalScale;
	normal = normalize( tbn * mapN );
#elif defined( USE_BUMPMAP )
	normal = perturbNormalArb( - vViewPosition, normal, dHdxy_fwd(), faceDirection );
#endif`,n0=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,i0=`#ifndef FLAT_SHADED
	varying vec3 vNormal;
	#ifdef USE_TANGENT
		varying vec3 vTangent;
		varying vec3 vBitangent;
	#endif
#endif`,s0=`#ifndef FLAT_SHADED
	vNormal = normalize( transformedNormal );
	#ifdef USE_TANGENT
		vTangent = normalize( transformedTangent );
		vBitangent = normalize( cross( vNormal, vTangent ) * tangent.w );
	#endif
#endif`,r0=`#ifdef USE_NORMALMAP
	uniform sampler2D normalMap;
	uniform vec2 normalScale;
#endif
#ifdef USE_NORMALMAP_OBJECTSPACE
	uniform mat3 normalMatrix;
#endif
#if ! defined ( USE_TANGENT ) && ( defined ( USE_NORMALMAP_TANGENTSPACE ) || defined ( USE_CLEARCOAT_NORMALMAP ) || defined( USE_ANISOTROPY ) )
	mat3 getTangentFrame( vec3 eye_pos, vec3 surf_norm, vec2 uv ) {
		vec3 q0 = dFdx( eye_pos.xyz );
		vec3 q1 = dFdy( eye_pos.xyz );
		vec2 st0 = dFdx( uv.st );
		vec2 st1 = dFdy( uv.st );
		vec3 N = surf_norm;
		vec3 q1perp = cross( q1, N );
		vec3 q0perp = cross( N, q0 );
		vec3 T = q1perp * st0.x + q0perp * st1.x;
		vec3 B = q1perp * st0.y + q0perp * st1.y;
		float det = max( dot( T, T ), dot( B, B ) );
		float scale = ( det == 0.0 ) ? 0.0 : inversesqrt( det );
		return mat3( T * scale, B * scale, N );
	}
#endif`,o0=`#ifdef USE_CLEARCOAT
	vec3 clearcoatNormal = nonPerturbedNormal;
#endif`,a0=`#ifdef USE_CLEARCOAT_NORMALMAP
	vec3 clearcoatMapN = texture2D( clearcoatNormalMap, vClearcoatNormalMapUv ).xyz * 2.0 - 1.0;
	clearcoatMapN.xy *= clearcoatNormalScale;
	clearcoatNormal = normalize( tbn2 * clearcoatMapN );
#endif`,c0=`#ifdef USE_CLEARCOATMAP
	uniform sampler2D clearcoatMap;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform sampler2D clearcoatNormalMap;
	uniform vec2 clearcoatNormalScale;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform sampler2D clearcoatRoughnessMap;
#endif`,l0=`#ifdef USE_IRIDESCENCEMAP
	uniform sampler2D iridescenceMap;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform sampler2D iridescenceThicknessMap;
#endif`,u0=`#ifdef OPAQUE
diffuseColor.a = 1.0;
#endif
#ifdef USE_TRANSMISSION
diffuseColor.a *= material.transmissionAlpha;
#endif
gl_FragColor = vec4( outgoingLight, diffuseColor.a );`,h0=`vec3 packNormalToRGB( const in vec3 normal ) {
	return normalize( normal ) * 0.5 + 0.5;
}
vec3 unpackRGBToNormal( const in vec3 rgb ) {
	return 2.0 * rgb.xyz - 1.0;
}
const float PackUpscale = 256. / 255.;const float UnpackDownscale = 255. / 256.;const float ShiftRight8 = 1. / 256.;
const float Inv255 = 1. / 255.;
const vec4 PackFactors = vec4( 1.0, 256.0, 256.0 * 256.0, 256.0 * 256.0 * 256.0 );
const vec2 UnpackFactors2 = vec2( UnpackDownscale, 1.0 / PackFactors.g );
const vec3 UnpackFactors3 = vec3( UnpackDownscale / PackFactors.rg, 1.0 / PackFactors.b );
const vec4 UnpackFactors4 = vec4( UnpackDownscale / PackFactors.rgb, 1.0 / PackFactors.a );
vec4 packDepthToRGBA( const in float v ) {
	if( v <= 0.0 )
		return vec4( 0., 0., 0., 0. );
	if( v >= 1.0 )
		return vec4( 1., 1., 1., 1. );
	float vuf;
	float af = modf( v * PackFactors.a, vuf );
	float bf = modf( vuf * ShiftRight8, vuf );
	float gf = modf( vuf * ShiftRight8, vuf );
	return vec4( vuf * Inv255, gf * PackUpscale, bf * PackUpscale, af );
}
vec3 packDepthToRGB( const in float v ) {
	if( v <= 0.0 )
		return vec3( 0., 0., 0. );
	if( v >= 1.0 )
		return vec3( 1., 1., 1. );
	float vuf;
	float bf = modf( v * PackFactors.b, vuf );
	float gf = modf( vuf * ShiftRight8, vuf );
	return vec3( vuf * Inv255, gf * PackUpscale, bf );
}
vec2 packDepthToRG( const in float v ) {
	if( v <= 0.0 )
		return vec2( 0., 0. );
	if( v >= 1.0 )
		return vec2( 1., 1. );
	float vuf;
	float gf = modf( v * 256., vuf );
	return vec2( vuf * Inv255, gf );
}
float unpackRGBAToDepth( const in vec4 v ) {
	return dot( v, UnpackFactors4 );
}
float unpackRGBToDepth( const in vec3 v ) {
	return dot( v, UnpackFactors3 );
}
float unpackRGToDepth( const in vec2 v ) {
	return v.r * UnpackFactors2.r + v.g * UnpackFactors2.g;
}
vec4 pack2HalfToRGBA( const in vec2 v ) {
	vec4 r = vec4( v.x, fract( v.x * 255.0 ), v.y, fract( v.y * 255.0 ) );
	return vec4( r.x - r.y / 255.0, r.y, r.z - r.w / 255.0, r.w );
}
vec2 unpackRGBATo2Half( const in vec4 v ) {
	return vec2( v.x + ( v.y / 255.0 ), v.z + ( v.w / 255.0 ) );
}
float viewZToOrthographicDepth( const in float viewZ, const in float near, const in float far ) {
	return ( viewZ + near ) / ( near - far );
}
float orthographicDepthToViewZ( const in float depth, const in float near, const in float far ) {
	return depth * ( near - far ) - near;
}
float viewZToPerspectiveDepth( const in float viewZ, const in float near, const in float far ) {
	return ( ( near + viewZ ) * far ) / ( ( far - near ) * viewZ );
}
float perspectiveDepthToViewZ( const in float depth, const in float near, const in float far ) {
	return ( near * far ) / ( ( far - near ) * depth - far );
}`,d0=`#ifdef PREMULTIPLIED_ALPHA
	gl_FragColor.rgb *= gl_FragColor.a;
#endif`,f0=`vec4 mvPosition = vec4( transformed, 1.0 );
#ifdef USE_BATCHING
	mvPosition = batchingMatrix * mvPosition;
#endif
#ifdef USE_INSTANCING
	mvPosition = instanceMatrix * mvPosition;
#endif
mvPosition = modelViewMatrix * mvPosition;
gl_Position = projectionMatrix * mvPosition;`,p0=`#ifdef DITHERING
	gl_FragColor.rgb = dithering( gl_FragColor.rgb );
#endif`,m0=`#ifdef DITHERING
	vec3 dithering( vec3 color ) {
		float grid_position = rand( gl_FragCoord.xy );
		vec3 dither_shift_RGB = vec3( 0.25 / 255.0, -0.25 / 255.0, 0.25 / 255.0 );
		dither_shift_RGB = mix( 2.0 * dither_shift_RGB, -2.0 * dither_shift_RGB, grid_position );
		return color + dither_shift_RGB;
	}
#endif`,g0=`float roughnessFactor = roughness;
#ifdef USE_ROUGHNESSMAP
	vec4 texelRoughness = texture2D( roughnessMap, vRoughnessMapUv );
	roughnessFactor *= texelRoughness.g;
#endif`,_0=`#ifdef USE_ROUGHNESSMAP
	uniform sampler2D roughnessMap;
#endif`,y0=`#if NUM_SPOT_LIGHT_COORDS > 0
	varying vec4 vSpotLightCoord[ NUM_SPOT_LIGHT_COORDS ];
#endif
#if NUM_SPOT_LIGHT_MAPS > 0
	uniform sampler2D spotLightMap[ NUM_SPOT_LIGHT_MAPS ];
#endif
#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
		uniform sampler2D directionalShadowMap[ NUM_DIR_LIGHT_SHADOWS ];
		varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];
		struct DirectionalLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
		uniform sampler2D spotShadowMap[ NUM_SPOT_LIGHT_SHADOWS ];
		struct SpotLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform SpotLightShadow spotLightShadows[ NUM_SPOT_LIGHT_SHADOWS ];
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		uniform sampler2D pointShadowMap[ NUM_POINT_LIGHT_SHADOWS ];
		varying vec4 vPointShadowCoord[ NUM_POINT_LIGHT_SHADOWS ];
		struct PointLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
			float shadowCameraNear;
			float shadowCameraFar;
		};
		uniform PointLightShadow pointLightShadows[ NUM_POINT_LIGHT_SHADOWS ];
	#endif
	float texture2DCompare( sampler2D depths, vec2 uv, float compare ) {
		return step( compare, unpackRGBAToDepth( texture2D( depths, uv ) ) );
	}
	vec2 texture2DDistribution( sampler2D shadow, vec2 uv ) {
		return unpackRGBATo2Half( texture2D( shadow, uv ) );
	}
	float VSMShadow (sampler2D shadow, vec2 uv, float compare ){
		float occlusion = 1.0;
		vec2 distribution = texture2DDistribution( shadow, uv );
		float hard_shadow = step( compare , distribution.x );
		if (hard_shadow != 1.0 ) {
			float distance = compare - distribution.x ;
			float variance = max( 0.00000, distribution.y * distribution.y );
			float softness_probability = variance / (variance + distance * distance );			softness_probability = clamp( ( softness_probability - 0.3 ) / ( 0.95 - 0.3 ), 0.0, 1.0 );			occlusion = clamp( max( hard_shadow, softness_probability ), 0.0, 1.0 );
		}
		return occlusion;
	}
	float getShadow( sampler2D shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord ) {
		float shadow = 1.0;
		shadowCoord.xyz /= shadowCoord.w;
		shadowCoord.z += shadowBias;
		bool inFrustum = shadowCoord.x >= 0.0 && shadowCoord.x <= 1.0 && shadowCoord.y >= 0.0 && shadowCoord.y <= 1.0;
		bool frustumTest = inFrustum && shadowCoord.z <= 1.0;
		if ( frustumTest ) {
		#if defined( SHADOWMAP_TYPE_PCF )
			vec2 texelSize = vec2( 1.0 ) / shadowMapSize;
			float dx0 = - texelSize.x * shadowRadius;
			float dy0 = - texelSize.y * shadowRadius;
			float dx1 = + texelSize.x * shadowRadius;
			float dy1 = + texelSize.y * shadowRadius;
			float dx2 = dx0 / 2.0;
			float dy2 = dy0 / 2.0;
			float dx3 = dx1 / 2.0;
			float dy3 = dy1 / 2.0;
			shadow = (
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, dy0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, dy2 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy, shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx2, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx3, dy3 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx0, dy1 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( 0.0, dy1 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, shadowCoord.xy + vec2( dx1, dy1 ), shadowCoord.z )
			) * ( 1.0 / 17.0 );
		#elif defined( SHADOWMAP_TYPE_PCF_SOFT )
			vec2 texelSize = vec2( 1.0 ) / shadowMapSize;
			float dx = texelSize.x;
			float dy = texelSize.y;
			vec2 uv = shadowCoord.xy;
			vec2 f = fract( uv * shadowMapSize + 0.5 );
			uv -= f * texelSize;
			shadow = (
				texture2DCompare( shadowMap, uv, shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + vec2( dx, 0.0 ), shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + vec2( 0.0, dy ), shadowCoord.z ) +
				texture2DCompare( shadowMap, uv + texelSize, shadowCoord.z ) +
				mix( texture2DCompare( shadowMap, uv + vec2( -dx, 0.0 ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, 0.0 ), shadowCoord.z ),
					 f.x ) +
				mix( texture2DCompare( shadowMap, uv + vec2( -dx, dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, dy ), shadowCoord.z ),
					 f.x ) +
				mix( texture2DCompare( shadowMap, uv + vec2( 0.0, -dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( 0.0, 2.0 * dy ), shadowCoord.z ),
					 f.y ) +
				mix( texture2DCompare( shadowMap, uv + vec2( dx, -dy ), shadowCoord.z ),
					 texture2DCompare( shadowMap, uv + vec2( dx, 2.0 * dy ), shadowCoord.z ),
					 f.y ) +
				mix( mix( texture2DCompare( shadowMap, uv + vec2( -dx, -dy ), shadowCoord.z ),
						  texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, -dy ), shadowCoord.z ),
						  f.x ),
					 mix( texture2DCompare( shadowMap, uv + vec2( -dx, 2.0 * dy ), shadowCoord.z ),
						  texture2DCompare( shadowMap, uv + vec2( 2.0 * dx, 2.0 * dy ), shadowCoord.z ),
						  f.x ),
					 f.y )
			) * ( 1.0 / 9.0 );
		#elif defined( SHADOWMAP_TYPE_VSM )
			shadow = VSMShadow( shadowMap, shadowCoord.xy, shadowCoord.z );
		#else
			shadow = texture2DCompare( shadowMap, shadowCoord.xy, shadowCoord.z );
		#endif
		}
		return mix( 1.0, shadow, shadowIntensity );
	}
	vec2 cubeToUV( vec3 v, float texelSizeY ) {
		vec3 absV = abs( v );
		float scaleToCube = 1.0 / max( absV.x, max( absV.y, absV.z ) );
		absV *= scaleToCube;
		v *= scaleToCube * ( 1.0 - 2.0 * texelSizeY );
		vec2 planar = v.xy;
		float almostATexel = 1.5 * texelSizeY;
		float almostOne = 1.0 - almostATexel;
		if ( absV.z >= almostOne ) {
			if ( v.z > 0.0 )
				planar.x = 4.0 - v.x;
		} else if ( absV.x >= almostOne ) {
			float signX = sign( v.x );
			planar.x = v.z * signX + 2.0 * signX;
		} else if ( absV.y >= almostOne ) {
			float signY = sign( v.y );
			planar.x = v.x + 2.0 * signY + 2.0;
			planar.y = v.z * signY - 2.0;
		}
		return vec2( 0.125, 0.25 ) * planar + vec2( 0.375, 0.75 );
	}
	float getPointShadow( sampler2D shadowMap, vec2 shadowMapSize, float shadowIntensity, float shadowBias, float shadowRadius, vec4 shadowCoord, float shadowCameraNear, float shadowCameraFar ) {
		float shadow = 1.0;
		vec3 lightToPosition = shadowCoord.xyz;
		
		float lightToPositionLength = length( lightToPosition );
		if ( lightToPositionLength - shadowCameraFar <= 0.0 && lightToPositionLength - shadowCameraNear >= 0.0 ) {
			float dp = ( lightToPositionLength - shadowCameraNear ) / ( shadowCameraFar - shadowCameraNear );			dp += shadowBias;
			vec3 bd3D = normalize( lightToPosition );
			vec2 texelSize = vec2( 1.0 ) / ( shadowMapSize * vec2( 4.0, 2.0 ) );
			#if defined( SHADOWMAP_TYPE_PCF ) || defined( SHADOWMAP_TYPE_PCF_SOFT ) || defined( SHADOWMAP_TYPE_VSM )
				vec2 offset = vec2( - 1, 1 ) * shadowRadius * texelSize.y;
				shadow = (
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xyy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yyy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xyx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yyx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xxy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yxy, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.xxx, texelSize.y ), dp ) +
					texture2DCompare( shadowMap, cubeToUV( bd3D + offset.yxx, texelSize.y ), dp )
				) * ( 1.0 / 9.0 );
			#else
				shadow = texture2DCompare( shadowMap, cubeToUV( bd3D, texelSize.y ), dp );
			#endif
		}
		return mix( 1.0, shadow, shadowIntensity );
	}
#endif`,v0=`#if NUM_SPOT_LIGHT_COORDS > 0
	uniform mat4 spotLightMatrix[ NUM_SPOT_LIGHT_COORDS ];
	varying vec4 vSpotLightCoord[ NUM_SPOT_LIGHT_COORDS ];
#endif
#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
		uniform mat4 directionalShadowMatrix[ NUM_DIR_LIGHT_SHADOWS ];
		varying vec4 vDirectionalShadowCoord[ NUM_DIR_LIGHT_SHADOWS ];
		struct DirectionalLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform DirectionalLightShadow directionalLightShadows[ NUM_DIR_LIGHT_SHADOWS ];
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
		struct SpotLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
		};
		uniform SpotLightShadow spotLightShadows[ NUM_SPOT_LIGHT_SHADOWS ];
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		uniform mat4 pointShadowMatrix[ NUM_POINT_LIGHT_SHADOWS ];
		varying vec4 vPointShadowCoord[ NUM_POINT_LIGHT_SHADOWS ];
		struct PointLightShadow {
			float shadowIntensity;
			float shadowBias;
			float shadowNormalBias;
			float shadowRadius;
			vec2 shadowMapSize;
			float shadowCameraNear;
			float shadowCameraFar;
		};
		uniform PointLightShadow pointLightShadows[ NUM_POINT_LIGHT_SHADOWS ];
	#endif
#endif`,x0=`#if ( defined( USE_SHADOWMAP ) && ( NUM_DIR_LIGHT_SHADOWS > 0 || NUM_POINT_LIGHT_SHADOWS > 0 ) ) || ( NUM_SPOT_LIGHT_COORDS > 0 )
	vec3 shadowWorldNormal = inverseTransformDirection( transformedNormal, viewMatrix );
	vec4 shadowWorldPosition;
#endif
#if defined( USE_SHADOWMAP )
	#if NUM_DIR_LIGHT_SHADOWS > 0
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_DIR_LIGHT_SHADOWS; i ++ ) {
			shadowWorldPosition = worldPosition + vec4( shadowWorldNormal * directionalLightShadows[ i ].shadowNormalBias, 0 );
			vDirectionalShadowCoord[ i ] = directionalShadowMatrix[ i ] * shadowWorldPosition;
		}
		#pragma unroll_loop_end
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
		#pragma unroll_loop_start
		for ( int i = 0; i < NUM_POINT_LIGHT_SHADOWS; i ++ ) {
			shadowWorldPosition = worldPosition + vec4( shadowWorldNormal * pointLightShadows[ i ].shadowNormalBias, 0 );
			vPointShadowCoord[ i ] = pointShadowMatrix[ i ] * shadowWorldPosition;
		}
		#pragma unroll_loop_end
	#endif
#endif
#if NUM_SPOT_LIGHT_COORDS > 0
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHT_COORDS; i ++ ) {
		shadowWorldPosition = worldPosition;
		#if ( defined( USE_SHADOWMAP ) && UNROLLED_LOOP_INDEX < NUM_SPOT_LIGHT_SHADOWS )
			shadowWorldPosition.xyz += shadowWorldNormal * spotLightShadows[ i ].shadowNormalBias;
		#endif
		vSpotLightCoord[ i ] = spotLightMatrix[ i ] * shadowWorldPosition;
	}
	#pragma unroll_loop_end
#endif`,S0=`float getShadowMask() {
	float shadow = 1.0;
	#ifdef USE_SHADOWMAP
	#if NUM_DIR_LIGHT_SHADOWS > 0
	DirectionalLightShadow directionalLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_DIR_LIGHT_SHADOWS; i ++ ) {
		directionalLight = directionalLightShadows[ i ];
		shadow *= receiveShadow ? getShadow( directionalShadowMap[ i ], directionalLight.shadowMapSize, directionalLight.shadowIntensity, directionalLight.shadowBias, directionalLight.shadowRadius, vDirectionalShadowCoord[ i ] ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#if NUM_SPOT_LIGHT_SHADOWS > 0
	SpotLightShadow spotLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_SPOT_LIGHT_SHADOWS; i ++ ) {
		spotLight = spotLightShadows[ i ];
		shadow *= receiveShadow ? getShadow( spotShadowMap[ i ], spotLight.shadowMapSize, spotLight.shadowIntensity, spotLight.shadowBias, spotLight.shadowRadius, vSpotLightCoord[ i ] ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#if NUM_POINT_LIGHT_SHADOWS > 0
	PointLightShadow pointLight;
	#pragma unroll_loop_start
	for ( int i = 0; i < NUM_POINT_LIGHT_SHADOWS; i ++ ) {
		pointLight = pointLightShadows[ i ];
		shadow *= receiveShadow ? getPointShadow( pointShadowMap[ i ], pointLight.shadowMapSize, pointLight.shadowIntensity, pointLight.shadowBias, pointLight.shadowRadius, vPointShadowCoord[ i ], pointLight.shadowCameraNear, pointLight.shadowCameraFar ) : 1.0;
	}
	#pragma unroll_loop_end
	#endif
	#endif
	return shadow;
}`,M0=`#ifdef USE_SKINNING
	mat4 boneMatX = getBoneMatrix( skinIndex.x );
	mat4 boneMatY = getBoneMatrix( skinIndex.y );
	mat4 boneMatZ = getBoneMatrix( skinIndex.z );
	mat4 boneMatW = getBoneMatrix( skinIndex.w );
#endif`,b0=`#ifdef USE_SKINNING
	uniform mat4 bindMatrix;
	uniform mat4 bindMatrixInverse;
	uniform highp sampler2D boneTexture;
	mat4 getBoneMatrix( const in float i ) {
		int size = textureSize( boneTexture, 0 ).x;
		int j = int( i ) * 4;
		int x = j % size;
		int y = j / size;
		vec4 v1 = texelFetch( boneTexture, ivec2( x, y ), 0 );
		vec4 v2 = texelFetch( boneTexture, ivec2( x + 1, y ), 0 );
		vec4 v3 = texelFetch( boneTexture, ivec2( x + 2, y ), 0 );
		vec4 v4 = texelFetch( boneTexture, ivec2( x + 3, y ), 0 );
		return mat4( v1, v2, v3, v4 );
	}
#endif`,E0=`#ifdef USE_SKINNING
	vec4 skinVertex = bindMatrix * vec4( transformed, 1.0 );
	vec4 skinned = vec4( 0.0 );
	skinned += boneMatX * skinVertex * skinWeight.x;
	skinned += boneMatY * skinVertex * skinWeight.y;
	skinned += boneMatZ * skinVertex * skinWeight.z;
	skinned += boneMatW * skinVertex * skinWeight.w;
	transformed = ( bindMatrixInverse * skinned ).xyz;
#endif`,T0=`#ifdef USE_SKINNING
	mat4 skinMatrix = mat4( 0.0 );
	skinMatrix += skinWeight.x * boneMatX;
	skinMatrix += skinWeight.y * boneMatY;
	skinMatrix += skinWeight.z * boneMatZ;
	skinMatrix += skinWeight.w * boneMatW;
	skinMatrix = bindMatrixInverse * skinMatrix * bindMatrix;
	objectNormal = vec4( skinMatrix * vec4( objectNormal, 0.0 ) ).xyz;
	#ifdef USE_TANGENT
		objectTangent = vec4( skinMatrix * vec4( objectTangent, 0.0 ) ).xyz;
	#endif
#endif`,A0=`float specularStrength;
#ifdef USE_SPECULARMAP
	vec4 texelSpecular = texture2D( specularMap, vSpecularMapUv );
	specularStrength = texelSpecular.r;
#else
	specularStrength = 1.0;
#endif`,C0=`#ifdef USE_SPECULARMAP
	uniform sampler2D specularMap;
#endif`,R0=`#if defined( TONE_MAPPING )
	gl_FragColor.rgb = toneMapping( gl_FragColor.rgb );
#endif`,w0=`#ifndef saturate
#define saturate( a ) clamp( a, 0.0, 1.0 )
#endif
uniform float toneMappingExposure;
vec3 LinearToneMapping( vec3 color ) {
	return saturate( toneMappingExposure * color );
}
vec3 ReinhardToneMapping( vec3 color ) {
	color *= toneMappingExposure;
	return saturate( color / ( vec3( 1.0 ) + color ) );
}
vec3 CineonToneMapping( vec3 color ) {
	color *= toneMappingExposure;
	color = max( vec3( 0.0 ), color - 0.004 );
	return pow( ( color * ( 6.2 * color + 0.5 ) ) / ( color * ( 6.2 * color + 1.7 ) + 0.06 ), vec3( 2.2 ) );
}
vec3 RRTAndODTFit( vec3 v ) {
	vec3 a = v * ( v + 0.0245786 ) - 0.000090537;
	vec3 b = v * ( 0.983729 * v + 0.4329510 ) + 0.238081;
	return a / b;
}
vec3 ACESFilmicToneMapping( vec3 color ) {
	const mat3 ACESInputMat = mat3(
		vec3( 0.59719, 0.07600, 0.02840 ),		vec3( 0.35458, 0.90834, 0.13383 ),
		vec3( 0.04823, 0.01566, 0.83777 )
	);
	const mat3 ACESOutputMat = mat3(
		vec3(  1.60475, -0.10208, -0.00327 ),		vec3( -0.53108,  1.10813, -0.07276 ),
		vec3( -0.07367, -0.00605,  1.07602 )
	);
	color *= toneMappingExposure / 0.6;
	color = ACESInputMat * color;
	color = RRTAndODTFit( color );
	color = ACESOutputMat * color;
	return saturate( color );
}
const mat3 LINEAR_REC2020_TO_LINEAR_SRGB = mat3(
	vec3( 1.6605, - 0.1246, - 0.0182 ),
	vec3( - 0.5876, 1.1329, - 0.1006 ),
	vec3( - 0.0728, - 0.0083, 1.1187 )
);
const mat3 LINEAR_SRGB_TO_LINEAR_REC2020 = mat3(
	vec3( 0.6274, 0.0691, 0.0164 ),
	vec3( 0.3293, 0.9195, 0.0880 ),
	vec3( 0.0433, 0.0113, 0.8956 )
);
vec3 agxDefaultContrastApprox( vec3 x ) {
	vec3 x2 = x * x;
	vec3 x4 = x2 * x2;
	return + 15.5 * x4 * x2
		- 40.14 * x4 * x
		+ 31.96 * x4
		- 6.868 * x2 * x
		+ 0.4298 * x2
		+ 0.1191 * x
		- 0.00232;
}
vec3 AgXToneMapping( vec3 color ) {
	const mat3 AgXInsetMatrix = mat3(
		vec3( 0.856627153315983, 0.137318972929847, 0.11189821299995 ),
		vec3( 0.0951212405381588, 0.761241990602591, 0.0767994186031903 ),
		vec3( 0.0482516061458583, 0.101439036467562, 0.811302368396859 )
	);
	const mat3 AgXOutsetMatrix = mat3(
		vec3( 1.1271005818144368, - 0.1413297634984383, - 0.14132976349843826 ),
		vec3( - 0.11060664309660323, 1.157823702216272, - 0.11060664309660294 ),
		vec3( - 0.016493938717834573, - 0.016493938717834257, 1.2519364065950405 )
	);
	const float AgxMinEv = - 12.47393;	const float AgxMaxEv = 4.026069;
	color *= toneMappingExposure;
	color = LINEAR_SRGB_TO_LINEAR_REC2020 * color;
	color = AgXInsetMatrix * color;
	color = max( color, 1e-10 );	color = log2( color );
	color = ( color - AgxMinEv ) / ( AgxMaxEv - AgxMinEv );
	color = clamp( color, 0.0, 1.0 );
	color = agxDefaultContrastApprox( color );
	color = AgXOutsetMatrix * color;
	color = pow( max( vec3( 0.0 ), color ), vec3( 2.2 ) );
	color = LINEAR_REC2020_TO_LINEAR_SRGB * color;
	color = clamp( color, 0.0, 1.0 );
	return color;
}
vec3 NeutralToneMapping( vec3 color ) {
	const float StartCompression = 0.8 - 0.04;
	const float Desaturation = 0.15;
	color *= toneMappingExposure;
	float x = min( color.r, min( color.g, color.b ) );
	float offset = x < 0.08 ? x - 6.25 * x * x : 0.04;
	color -= offset;
	float peak = max( color.r, max( color.g, color.b ) );
	if ( peak < StartCompression ) return color;
	float d = 1. - StartCompression;
	float newPeak = 1. - d * d / ( peak + d - StartCompression );
	color *= newPeak / peak;
	float g = 1. - 1. / ( Desaturation * ( peak - newPeak ) + 1. );
	return mix( color, vec3( newPeak ), g );
}
vec3 CustomToneMapping( vec3 color ) { return color; }`,P0=`#ifdef USE_TRANSMISSION
	material.transmission = transmission;
	material.transmissionAlpha = 1.0;
	material.thickness = thickness;
	material.attenuationDistance = attenuationDistance;
	material.attenuationColor = attenuationColor;
	#ifdef USE_TRANSMISSIONMAP
		material.transmission *= texture2D( transmissionMap, vTransmissionMapUv ).r;
	#endif
	#ifdef USE_THICKNESSMAP
		material.thickness *= texture2D( thicknessMap, vThicknessMapUv ).g;
	#endif
	vec3 pos = vWorldPosition;
	vec3 v = normalize( cameraPosition - pos );
	vec3 n = inverseTransformDirection( normal, viewMatrix );
	vec4 transmitted = getIBLVolumeRefraction(
		n, v, material.roughness, material.diffuseColor, material.specularColor, material.specularF90,
		pos, modelMatrix, viewMatrix, projectionMatrix, material.dispersion, material.ior, material.thickness,
		material.attenuationColor, material.attenuationDistance );
	material.transmissionAlpha = mix( material.transmissionAlpha, transmitted.a, material.transmission );
	totalDiffuse = mix( totalDiffuse, transmitted.rgb, material.transmission );
#endif`,L0=`#ifdef USE_TRANSMISSION
	uniform float transmission;
	uniform float thickness;
	uniform float attenuationDistance;
	uniform vec3 attenuationColor;
	#ifdef USE_TRANSMISSIONMAP
		uniform sampler2D transmissionMap;
	#endif
	#ifdef USE_THICKNESSMAP
		uniform sampler2D thicknessMap;
	#endif
	uniform vec2 transmissionSamplerSize;
	uniform sampler2D transmissionSamplerMap;
	uniform mat4 modelMatrix;
	uniform mat4 projectionMatrix;
	varying vec3 vWorldPosition;
	float w0( float a ) {
		return ( 1.0 / 6.0 ) * ( a * ( a * ( - a + 3.0 ) - 3.0 ) + 1.0 );
	}
	float w1( float a ) {
		return ( 1.0 / 6.0 ) * ( a *  a * ( 3.0 * a - 6.0 ) + 4.0 );
	}
	float w2( float a ){
		return ( 1.0 / 6.0 ) * ( a * ( a * ( - 3.0 * a + 3.0 ) + 3.0 ) + 1.0 );
	}
	float w3( float a ) {
		return ( 1.0 / 6.0 ) * ( a * a * a );
	}
	float g0( float a ) {
		return w0( a ) + w1( a );
	}
	float g1( float a ) {
		return w2( a ) + w3( a );
	}
	float h0( float a ) {
		return - 1.0 + w1( a ) / ( w0( a ) + w1( a ) );
	}
	float h1( float a ) {
		return 1.0 + w3( a ) / ( w2( a ) + w3( a ) );
	}
	vec4 bicubic( sampler2D tex, vec2 uv, vec4 texelSize, float lod ) {
		uv = uv * texelSize.zw + 0.5;
		vec2 iuv = floor( uv );
		vec2 fuv = fract( uv );
		float g0x = g0( fuv.x );
		float g1x = g1( fuv.x );
		float h0x = h0( fuv.x );
		float h1x = h1( fuv.x );
		float h0y = h0( fuv.y );
		float h1y = h1( fuv.y );
		vec2 p0 = ( vec2( iuv.x + h0x, iuv.y + h0y ) - 0.5 ) * texelSize.xy;
		vec2 p1 = ( vec2( iuv.x + h1x, iuv.y + h0y ) - 0.5 ) * texelSize.xy;
		vec2 p2 = ( vec2( iuv.x + h0x, iuv.y + h1y ) - 0.5 ) * texelSize.xy;
		vec2 p3 = ( vec2( iuv.x + h1x, iuv.y + h1y ) - 0.5 ) * texelSize.xy;
		return g0( fuv.y ) * ( g0x * textureLod( tex, p0, lod ) + g1x * textureLod( tex, p1, lod ) ) +
			g1( fuv.y ) * ( g0x * textureLod( tex, p2, lod ) + g1x * textureLod( tex, p3, lod ) );
	}
	vec4 textureBicubic( sampler2D sampler, vec2 uv, float lod ) {
		vec2 fLodSize = vec2( textureSize( sampler, int( lod ) ) );
		vec2 cLodSize = vec2( textureSize( sampler, int( lod + 1.0 ) ) );
		vec2 fLodSizeInv = 1.0 / fLodSize;
		vec2 cLodSizeInv = 1.0 / cLodSize;
		vec4 fSample = bicubic( sampler, uv, vec4( fLodSizeInv, fLodSize ), floor( lod ) );
		vec4 cSample = bicubic( sampler, uv, vec4( cLodSizeInv, cLodSize ), ceil( lod ) );
		return mix( fSample, cSample, fract( lod ) );
	}
	vec3 getVolumeTransmissionRay( const in vec3 n, const in vec3 v, const in float thickness, const in float ior, const in mat4 modelMatrix ) {
		vec3 refractionVector = refract( - v, normalize( n ), 1.0 / ior );
		vec3 modelScale;
		modelScale.x = length( vec3( modelMatrix[ 0 ].xyz ) );
		modelScale.y = length( vec3( modelMatrix[ 1 ].xyz ) );
		modelScale.z = length( vec3( modelMatrix[ 2 ].xyz ) );
		return normalize( refractionVector ) * thickness * modelScale;
	}
	float applyIorToRoughness( const in float roughness, const in float ior ) {
		return roughness * clamp( ior * 2.0 - 2.0, 0.0, 1.0 );
	}
	vec4 getTransmissionSample( const in vec2 fragCoord, const in float roughness, const in float ior ) {
		float lod = log2( transmissionSamplerSize.x ) * applyIorToRoughness( roughness, ior );
		return textureBicubic( transmissionSamplerMap, fragCoord.xy, lod );
	}
	vec3 volumeAttenuation( const in float transmissionDistance, const in vec3 attenuationColor, const in float attenuationDistance ) {
		if ( isinf( attenuationDistance ) ) {
			return vec3( 1.0 );
		} else {
			vec3 attenuationCoefficient = -log( attenuationColor ) / attenuationDistance;
			vec3 transmittance = exp( - attenuationCoefficient * transmissionDistance );			return transmittance;
		}
	}
	vec4 getIBLVolumeRefraction( const in vec3 n, const in vec3 v, const in float roughness, const in vec3 diffuseColor,
		const in vec3 specularColor, const in float specularF90, const in vec3 position, const in mat4 modelMatrix,
		const in mat4 viewMatrix, const in mat4 projMatrix, const in float dispersion, const in float ior, const in float thickness,
		const in vec3 attenuationColor, const in float attenuationDistance ) {
		vec4 transmittedLight;
		vec3 transmittance;
		#ifdef USE_DISPERSION
			float halfSpread = ( ior - 1.0 ) * 0.025 * dispersion;
			vec3 iors = vec3( ior - halfSpread, ior, ior + halfSpread );
			for ( int i = 0; i < 3; i ++ ) {
				vec3 transmissionRay = getVolumeTransmissionRay( n, v, thickness, iors[ i ], modelMatrix );
				vec3 refractedRayExit = position + transmissionRay;
				vec4 ndcPos = projMatrix * viewMatrix * vec4( refractedRayExit, 1.0 );
				vec2 refractionCoords = ndcPos.xy / ndcPos.w;
				refractionCoords += 1.0;
				refractionCoords /= 2.0;
				vec4 transmissionSample = getTransmissionSample( refractionCoords, roughness, iors[ i ] );
				transmittedLight[ i ] = transmissionSample[ i ];
				transmittedLight.a += transmissionSample.a;
				transmittance[ i ] = diffuseColor[ i ] * volumeAttenuation( length( transmissionRay ), attenuationColor, attenuationDistance )[ i ];
			}
			transmittedLight.a /= 3.0;
		#else
			vec3 transmissionRay = getVolumeTransmissionRay( n, v, thickness, ior, modelMatrix );
			vec3 refractedRayExit = position + transmissionRay;
			vec4 ndcPos = projMatrix * viewMatrix * vec4( refractedRayExit, 1.0 );
			vec2 refractionCoords = ndcPos.xy / ndcPos.w;
			refractionCoords += 1.0;
			refractionCoords /= 2.0;
			transmittedLight = getTransmissionSample( refractionCoords, roughness, ior );
			transmittance = diffuseColor * volumeAttenuation( length( transmissionRay ), attenuationColor, attenuationDistance );
		#endif
		vec3 attenuatedColor = transmittance * transmittedLight.rgb;
		vec3 F = EnvironmentBRDF( n, v, specularColor, specularF90, roughness );
		float transmittanceFactor = ( transmittance.r + transmittance.g + transmittance.b ) / 3.0;
		return vec4( ( 1.0 - F ) * attenuatedColor, 1.0 - ( 1.0 - transmittedLight.a ) * transmittanceFactor );
	}
#endif`,I0=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	varying vec2 vUv;
#endif
#ifdef USE_MAP
	varying vec2 vMapUv;
#endif
#ifdef USE_ALPHAMAP
	varying vec2 vAlphaMapUv;
#endif
#ifdef USE_LIGHTMAP
	varying vec2 vLightMapUv;
#endif
#ifdef USE_AOMAP
	varying vec2 vAoMapUv;
#endif
#ifdef USE_BUMPMAP
	varying vec2 vBumpMapUv;
#endif
#ifdef USE_NORMALMAP
	varying vec2 vNormalMapUv;
#endif
#ifdef USE_EMISSIVEMAP
	varying vec2 vEmissiveMapUv;
#endif
#ifdef USE_METALNESSMAP
	varying vec2 vMetalnessMapUv;
#endif
#ifdef USE_ROUGHNESSMAP
	varying vec2 vRoughnessMapUv;
#endif
#ifdef USE_ANISOTROPYMAP
	varying vec2 vAnisotropyMapUv;
#endif
#ifdef USE_CLEARCOATMAP
	varying vec2 vClearcoatMapUv;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	varying vec2 vClearcoatNormalMapUv;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	varying vec2 vClearcoatRoughnessMapUv;
#endif
#ifdef USE_IRIDESCENCEMAP
	varying vec2 vIridescenceMapUv;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	varying vec2 vIridescenceThicknessMapUv;
#endif
#ifdef USE_SHEEN_COLORMAP
	varying vec2 vSheenColorMapUv;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	varying vec2 vSheenRoughnessMapUv;
#endif
#ifdef USE_SPECULARMAP
	varying vec2 vSpecularMapUv;
#endif
#ifdef USE_SPECULAR_COLORMAP
	varying vec2 vSpecularColorMapUv;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	varying vec2 vSpecularIntensityMapUv;
#endif
#ifdef USE_TRANSMISSIONMAP
	uniform mat3 transmissionMapTransform;
	varying vec2 vTransmissionMapUv;
#endif
#ifdef USE_THICKNESSMAP
	uniform mat3 thicknessMapTransform;
	varying vec2 vThicknessMapUv;
#endif`,D0=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	varying vec2 vUv;
#endif
#ifdef USE_MAP
	uniform mat3 mapTransform;
	varying vec2 vMapUv;
#endif
#ifdef USE_ALPHAMAP
	uniform mat3 alphaMapTransform;
	varying vec2 vAlphaMapUv;
#endif
#ifdef USE_LIGHTMAP
	uniform mat3 lightMapTransform;
	varying vec2 vLightMapUv;
#endif
#ifdef USE_AOMAP
	uniform mat3 aoMapTransform;
	varying vec2 vAoMapUv;
#endif
#ifdef USE_BUMPMAP
	uniform mat3 bumpMapTransform;
	varying vec2 vBumpMapUv;
#endif
#ifdef USE_NORMALMAP
	uniform mat3 normalMapTransform;
	varying vec2 vNormalMapUv;
#endif
#ifdef USE_DISPLACEMENTMAP
	uniform mat3 displacementMapTransform;
	varying vec2 vDisplacementMapUv;
#endif
#ifdef USE_EMISSIVEMAP
	uniform mat3 emissiveMapTransform;
	varying vec2 vEmissiveMapUv;
#endif
#ifdef USE_METALNESSMAP
	uniform mat3 metalnessMapTransform;
	varying vec2 vMetalnessMapUv;
#endif
#ifdef USE_ROUGHNESSMAP
	uniform mat3 roughnessMapTransform;
	varying vec2 vRoughnessMapUv;
#endif
#ifdef USE_ANISOTROPYMAP
	uniform mat3 anisotropyMapTransform;
	varying vec2 vAnisotropyMapUv;
#endif
#ifdef USE_CLEARCOATMAP
	uniform mat3 clearcoatMapTransform;
	varying vec2 vClearcoatMapUv;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	uniform mat3 clearcoatNormalMapTransform;
	varying vec2 vClearcoatNormalMapUv;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	uniform mat3 clearcoatRoughnessMapTransform;
	varying vec2 vClearcoatRoughnessMapUv;
#endif
#ifdef USE_SHEEN_COLORMAP
	uniform mat3 sheenColorMapTransform;
	varying vec2 vSheenColorMapUv;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	uniform mat3 sheenRoughnessMapTransform;
	varying vec2 vSheenRoughnessMapUv;
#endif
#ifdef USE_IRIDESCENCEMAP
	uniform mat3 iridescenceMapTransform;
	varying vec2 vIridescenceMapUv;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	uniform mat3 iridescenceThicknessMapTransform;
	varying vec2 vIridescenceThicknessMapUv;
#endif
#ifdef USE_SPECULARMAP
	uniform mat3 specularMapTransform;
	varying vec2 vSpecularMapUv;
#endif
#ifdef USE_SPECULAR_COLORMAP
	uniform mat3 specularColorMapTransform;
	varying vec2 vSpecularColorMapUv;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	uniform mat3 specularIntensityMapTransform;
	varying vec2 vSpecularIntensityMapUv;
#endif
#ifdef USE_TRANSMISSIONMAP
	uniform mat3 transmissionMapTransform;
	varying vec2 vTransmissionMapUv;
#endif
#ifdef USE_THICKNESSMAP
	uniform mat3 thicknessMapTransform;
	varying vec2 vThicknessMapUv;
#endif`,N0=`#if defined( USE_UV ) || defined( USE_ANISOTROPY )
	vUv = vec3( uv, 1 ).xy;
#endif
#ifdef USE_MAP
	vMapUv = ( mapTransform * vec3( MAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ALPHAMAP
	vAlphaMapUv = ( alphaMapTransform * vec3( ALPHAMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_LIGHTMAP
	vLightMapUv = ( lightMapTransform * vec3( LIGHTMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_AOMAP
	vAoMapUv = ( aoMapTransform * vec3( AOMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_BUMPMAP
	vBumpMapUv = ( bumpMapTransform * vec3( BUMPMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_NORMALMAP
	vNormalMapUv = ( normalMapTransform * vec3( NORMALMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_DISPLACEMENTMAP
	vDisplacementMapUv = ( displacementMapTransform * vec3( DISPLACEMENTMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_EMISSIVEMAP
	vEmissiveMapUv = ( emissiveMapTransform * vec3( EMISSIVEMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_METALNESSMAP
	vMetalnessMapUv = ( metalnessMapTransform * vec3( METALNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ROUGHNESSMAP
	vRoughnessMapUv = ( roughnessMapTransform * vec3( ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_ANISOTROPYMAP
	vAnisotropyMapUv = ( anisotropyMapTransform * vec3( ANISOTROPYMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOATMAP
	vClearcoatMapUv = ( clearcoatMapTransform * vec3( CLEARCOATMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOAT_NORMALMAP
	vClearcoatNormalMapUv = ( clearcoatNormalMapTransform * vec3( CLEARCOAT_NORMALMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_CLEARCOAT_ROUGHNESSMAP
	vClearcoatRoughnessMapUv = ( clearcoatRoughnessMapTransform * vec3( CLEARCOAT_ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_IRIDESCENCEMAP
	vIridescenceMapUv = ( iridescenceMapTransform * vec3( IRIDESCENCEMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_IRIDESCENCE_THICKNESSMAP
	vIridescenceThicknessMapUv = ( iridescenceThicknessMapTransform * vec3( IRIDESCENCE_THICKNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SHEEN_COLORMAP
	vSheenColorMapUv = ( sheenColorMapTransform * vec3( SHEEN_COLORMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SHEEN_ROUGHNESSMAP
	vSheenRoughnessMapUv = ( sheenRoughnessMapTransform * vec3( SHEEN_ROUGHNESSMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULARMAP
	vSpecularMapUv = ( specularMapTransform * vec3( SPECULARMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULAR_COLORMAP
	vSpecularColorMapUv = ( specularColorMapTransform * vec3( SPECULAR_COLORMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_SPECULAR_INTENSITYMAP
	vSpecularIntensityMapUv = ( specularIntensityMapTransform * vec3( SPECULAR_INTENSITYMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_TRANSMISSIONMAP
	vTransmissionMapUv = ( transmissionMapTransform * vec3( TRANSMISSIONMAP_UV, 1 ) ).xy;
#endif
#ifdef USE_THICKNESSMAP
	vThicknessMapUv = ( thicknessMapTransform * vec3( THICKNESSMAP_UV, 1 ) ).xy;
#endif`,U0=`#if defined( USE_ENVMAP ) || defined( DISTANCE ) || defined ( USE_SHADOWMAP ) || defined ( USE_TRANSMISSION ) || NUM_SPOT_LIGHT_COORDS > 0
	vec4 worldPosition = vec4( transformed, 1.0 );
	#ifdef USE_BATCHING
		worldPosition = batchingMatrix * worldPosition;
	#endif
	#ifdef USE_INSTANCING
		worldPosition = instanceMatrix * worldPosition;
	#endif
	worldPosition = modelMatrix * worldPosition;
#endif`;const F0=`varying vec2 vUv;
uniform mat3 uvTransform;
void main() {
	vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	gl_Position = vec4( position.xy, 1.0, 1.0 );
}`,O0=`uniform sampler2D t2D;
uniform float backgroundIntensity;
varying vec2 vUv;
void main() {
	vec4 texColor = texture2D( t2D, vUv );
	#ifdef DECODE_VIDEO_TEXTURE
		texColor = vec4( mix( pow( texColor.rgb * 0.9478672986 + vec3( 0.0521327014 ), vec3( 2.4 ) ), texColor.rgb * 0.0773993808, vec3( lessThanEqual( texColor.rgb, vec3( 0.04045 ) ) ) ), texColor.w );
	#endif
	texColor.rgb *= backgroundIntensity;
	gl_FragColor = texColor;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,B0=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,k0=`#ifdef ENVMAP_TYPE_CUBE
	uniform samplerCube envMap;
#elif defined( ENVMAP_TYPE_CUBE_UV )
	uniform sampler2D envMap;
#endif
uniform float flipEnvMap;
uniform float backgroundBlurriness;
uniform float backgroundIntensity;
uniform mat3 backgroundRotation;
varying vec3 vWorldDirection;
#include <cube_uv_reflection_fragment>
void main() {
	#ifdef ENVMAP_TYPE_CUBE
		vec4 texColor = textureCube( envMap, backgroundRotation * vec3( flipEnvMap * vWorldDirection.x, vWorldDirection.yz ) );
	#elif defined( ENVMAP_TYPE_CUBE_UV )
		vec4 texColor = textureCubeUV( envMap, backgroundRotation * vWorldDirection, backgroundBlurriness );
	#else
		vec4 texColor = vec4( 0.0, 0.0, 0.0, 1.0 );
	#endif
	texColor.rgb *= backgroundIntensity;
	gl_FragColor = texColor;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,z0=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
	gl_Position.z = gl_Position.w;
}`,H0=`uniform samplerCube tCube;
uniform float tFlip;
uniform float opacity;
varying vec3 vWorldDirection;
void main() {
	vec4 texColor = textureCube( tCube, vec3( tFlip * vWorldDirection.x, vWorldDirection.yz ) );
	gl_FragColor = texColor;
	gl_FragColor.a *= opacity;
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,G0=`#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
varying vec2 vHighPrecisionZW;
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <skinbase_vertex>
	#include <morphinstance_vertex>
	#ifdef USE_DISPLACEMENTMAP
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vHighPrecisionZW = gl_Position.zw;
}`,V0=`#if DEPTH_PACKING == 3200
	uniform float opacity;
#endif
#include <common>
#include <packing>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
varying vec2 vHighPrecisionZW;
void main() {
	vec4 diffuseColor = vec4( 1.0 );
	#include <clipping_planes_fragment>
	#if DEPTH_PACKING == 3200
		diffuseColor.a = opacity;
	#endif
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <logdepthbuf_fragment>
	float fragCoordZ = 0.5 * vHighPrecisionZW[0] / vHighPrecisionZW[1] + 0.5;
	#if DEPTH_PACKING == 3200
		gl_FragColor = vec4( vec3( 1.0 - fragCoordZ ), opacity );
	#elif DEPTH_PACKING == 3201
		gl_FragColor = packDepthToRGBA( fragCoordZ );
	#elif DEPTH_PACKING == 3202
		gl_FragColor = vec4( packDepthToRGB( fragCoordZ ), 1.0 );
	#elif DEPTH_PACKING == 3203
		gl_FragColor = vec4( packDepthToRG( fragCoordZ ), 0.0, 1.0 );
	#endif
}`,W0=`#define DISTANCE
varying vec3 vWorldPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <skinbase_vertex>
	#include <morphinstance_vertex>
	#ifdef USE_DISPLACEMENTMAP
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <worldpos_vertex>
	#include <clipping_planes_vertex>
	vWorldPosition = worldPosition.xyz;
}`,X0=`#define DISTANCE
uniform vec3 referencePosition;
uniform float nearDistance;
uniform float farDistance;
varying vec3 vWorldPosition;
#include <common>
#include <packing>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <clipping_planes_pars_fragment>
void main () {
	vec4 diffuseColor = vec4( 1.0 );
	#include <clipping_planes_fragment>
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	float dist = length( vWorldPosition - referencePosition );
	dist = ( dist - nearDistance ) / ( farDistance - nearDistance );
	dist = saturate( dist );
	gl_FragColor = packDepthToRGBA( dist );
}`,q0=`varying vec3 vWorldDirection;
#include <common>
void main() {
	vWorldDirection = transformDirection( position, modelMatrix );
	#include <begin_vertex>
	#include <project_vertex>
}`,Y0=`uniform sampler2D tEquirect;
varying vec3 vWorldDirection;
#include <common>
void main() {
	vec3 direction = normalize( vWorldDirection );
	vec2 sampleUV = equirectUv( direction );
	gl_FragColor = texture2D( tEquirect, sampleUV );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
}`,$0=`uniform float scale;
attribute float lineDistance;
varying float vLineDistance;
#include <common>
#include <uv_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	vLineDistance = scale * lineDistance;
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
}`,j0=`uniform vec3 diffuse;
uniform float opacity;
uniform float dashSize;
uniform float totalSize;
varying float vLineDistance;
#include <common>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	if ( mod( vLineDistance, totalSize ) > dashSize ) {
		discard;
	}
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
}`,Z0=`#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#if defined ( USE_ENVMAP ) || defined ( USE_SKINNING )
		#include <beginnormal_vertex>
		#include <morphnormal_vertex>
		#include <skinbase_vertex>
		#include <skinnormal_vertex>
		#include <defaultnormal_vertex>
	#endif
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <fog_vertex>
}`,K0=`uniform vec3 diffuse;
uniform float opacity;
#ifndef FLAT_SHADED
	varying vec3 vNormal;
#endif
#include <common>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	#ifdef USE_LIGHTMAP
		vec4 lightMapTexel = texture2D( lightMap, vLightMapUv );
		reflectedLight.indirectDiffuse += lightMapTexel.rgb * lightMapIntensity * RECIPROCAL_PI;
	#else
		reflectedLight.indirectDiffuse += vec3( 1.0 );
	#endif
	#include <aomap_fragment>
	reflectedLight.indirectDiffuse *= diffuseColor.rgb;
	vec3 outgoingLight = reflectedLight.indirectDiffuse;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,J0=`#define LAMBERT
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,Q0=`#define LAMBERT
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_lambert_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_lambert_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,ey=`#define MATCAP
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <color_pars_vertex>
#include <displacementmap_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
	vViewPosition = - mvPosition.xyz;
}`,ty=`#define MATCAP
uniform vec3 diffuse;
uniform float opacity;
uniform sampler2D matcap;
varying vec3 vViewPosition;
#include <common>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <normal_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	vec3 viewDir = normalize( vViewPosition );
	vec3 x = normalize( vec3( viewDir.z, 0.0, - viewDir.x ) );
	vec3 y = cross( viewDir, x );
	vec2 uv = vec2( dot( x, normal ), dot( y, normal ) ) * 0.495 + 0.5;
	#ifdef USE_MATCAP
		vec4 matcapColor = texture2D( matcap, uv );
	#else
		vec4 matcapColor = vec4( vec3( mix( 0.2, 0.8, uv.y ) ), 1.0 );
	#endif
	vec3 outgoingLight = diffuseColor.rgb * matcapColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,ny=`#define NORMAL
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	varying vec3 vViewPosition;
#endif
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	vViewPosition = - mvPosition.xyz;
#endif
}`,iy=`#define NORMAL
uniform float opacity;
#if defined( FLAT_SHADED ) || defined( USE_BUMPMAP ) || defined( USE_NORMALMAP_TANGENTSPACE )
	varying vec3 vViewPosition;
#endif
#include <packing>
#include <uv_pars_fragment>
#include <normal_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( 0.0, 0.0, 0.0, opacity );
	#include <clipping_planes_fragment>
	#include <logdepthbuf_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	gl_FragColor = vec4( packNormalToRGB( normal ), diffuseColor.a );
	#ifdef OPAQUE
		gl_FragColor.a = 1.0;
	#endif
}`,sy=`#define PHONG
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <envmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <envmap_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,ry=`#define PHONG
uniform vec3 diffuse;
uniform vec3 emissive;
uniform vec3 specular;
uniform float shininess;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_phong_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <specularmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <specularmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_phong_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + reflectedLight.directSpecular + reflectedLight.indirectSpecular + totalEmissiveRadiance;
	#include <envmap_fragment>
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,oy=`#define STANDARD
varying vec3 vViewPosition;
#ifdef USE_TRANSMISSION
	varying vec3 vWorldPosition;
#endif
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
#ifdef USE_TRANSMISSION
	vWorldPosition = worldPosition.xyz;
#endif
}`,ay=`#define STANDARD
#ifdef PHYSICAL
	#define IOR
	#define USE_SPECULAR
#endif
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float roughness;
uniform float metalness;
uniform float opacity;
#ifdef IOR
	uniform float ior;
#endif
#ifdef USE_SPECULAR
	uniform float specularIntensity;
	uniform vec3 specularColor;
	#ifdef USE_SPECULAR_COLORMAP
		uniform sampler2D specularColorMap;
	#endif
	#ifdef USE_SPECULAR_INTENSITYMAP
		uniform sampler2D specularIntensityMap;
	#endif
#endif
#ifdef USE_CLEARCOAT
	uniform float clearcoat;
	uniform float clearcoatRoughness;
#endif
#ifdef USE_DISPERSION
	uniform float dispersion;
#endif
#ifdef USE_IRIDESCENCE
	uniform float iridescence;
	uniform float iridescenceIOR;
	uniform float iridescenceThicknessMinimum;
	uniform float iridescenceThicknessMaximum;
#endif
#ifdef USE_SHEEN
	uniform vec3 sheenColor;
	uniform float sheenRoughness;
	#ifdef USE_SHEEN_COLORMAP
		uniform sampler2D sheenColorMap;
	#endif
	#ifdef USE_SHEEN_ROUGHNESSMAP
		uniform sampler2D sheenRoughnessMap;
	#endif
#endif
#ifdef USE_ANISOTROPY
	uniform vec2 anisotropyVector;
	#ifdef USE_ANISOTROPYMAP
		uniform sampler2D anisotropyMap;
	#endif
#endif
varying vec3 vViewPosition;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <iridescence_fragment>
#include <cube_uv_reflection_fragment>
#include <envmap_common_pars_fragment>
#include <envmap_physical_pars_fragment>
#include <fog_pars_fragment>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_physical_pars_fragment>
#include <transmission_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <clearcoat_pars_fragment>
#include <iridescence_pars_fragment>
#include <roughnessmap_pars_fragment>
#include <metalnessmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <roughnessmap_fragment>
	#include <metalnessmap_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <clearcoat_normal_fragment_begin>
	#include <clearcoat_normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_physical_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 totalDiffuse = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse;
	vec3 totalSpecular = reflectedLight.directSpecular + reflectedLight.indirectSpecular;
	#include <transmission_fragment>
	vec3 outgoingLight = totalDiffuse + totalSpecular + totalEmissiveRadiance;
	#ifdef USE_SHEEN
		float sheenEnergyComp = 1.0 - 0.157 * max3( material.sheenColor );
		outgoingLight = outgoingLight * sheenEnergyComp + sheenSpecularDirect + sheenSpecularIndirect;
	#endif
	#ifdef USE_CLEARCOAT
		float dotNVcc = saturate( dot( geometryClearcoatNormal, geometryViewDir ) );
		vec3 Fcc = F_Schlick( material.clearcoatF0, material.clearcoatF90, dotNVcc );
		outgoingLight = outgoingLight * ( 1.0 - material.clearcoat * Fcc ) + ( clearcoatSpecularDirect + clearcoatSpecularIndirect ) * material.clearcoat;
	#endif
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,cy=`#define TOON
varying vec3 vViewPosition;
#include <common>
#include <batching_pars_vertex>
#include <uv_pars_vertex>
#include <displacementmap_pars_vertex>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <normal_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <shadowmap_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <normal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <displacementmap_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	vViewPosition = - mvPosition.xyz;
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,ly=`#define TOON
uniform vec3 diffuse;
uniform vec3 emissive;
uniform float opacity;
#include <common>
#include <packing>
#include <dithering_pars_fragment>
#include <color_pars_fragment>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <aomap_pars_fragment>
#include <lightmap_pars_fragment>
#include <emissivemap_pars_fragment>
#include <gradientmap_pars_fragment>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <normal_pars_fragment>
#include <lights_toon_pars_fragment>
#include <shadowmap_pars_fragment>
#include <bumpmap_pars_fragment>
#include <normalmap_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	ReflectedLight reflectedLight = ReflectedLight( vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ), vec3( 0.0 ) );
	vec3 totalEmissiveRadiance = emissive;
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <color_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	#include <normal_fragment_begin>
	#include <normal_fragment_maps>
	#include <emissivemap_fragment>
	#include <lights_toon_fragment>
	#include <lights_fragment_begin>
	#include <lights_fragment_maps>
	#include <lights_fragment_end>
	#include <aomap_fragment>
	vec3 outgoingLight = reflectedLight.directDiffuse + reflectedLight.indirectDiffuse + totalEmissiveRadiance;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
	#include <dithering_fragment>
}`,uy=`uniform float size;
uniform float scale;
#include <common>
#include <color_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
#ifdef USE_POINTS_UV
	varying vec2 vUv;
	uniform mat3 uvTransform;
#endif
void main() {
	#ifdef USE_POINTS_UV
		vUv = ( uvTransform * vec3( uv, 1 ) ).xy;
	#endif
	#include <color_vertex>
	#include <morphinstance_vertex>
	#include <morphcolor_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <project_vertex>
	gl_PointSize = size;
	#ifdef USE_SIZEATTENUATION
		bool isPerspective = isPerspectiveMatrix( projectionMatrix );
		if ( isPerspective ) gl_PointSize *= ( scale / - mvPosition.z );
	#endif
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <worldpos_vertex>
	#include <fog_vertex>
}`,hy=`uniform vec3 diffuse;
uniform float opacity;
#include <common>
#include <color_pars_fragment>
#include <map_particle_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_particle_fragment>
	#include <color_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
	#include <premultiplied_alpha_fragment>
}`,dy=`#include <common>
#include <batching_pars_vertex>
#include <fog_pars_vertex>
#include <morphtarget_pars_vertex>
#include <skinning_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <shadowmap_pars_vertex>
void main() {
	#include <batching_vertex>
	#include <beginnormal_vertex>
	#include <morphinstance_vertex>
	#include <morphnormal_vertex>
	#include <skinbase_vertex>
	#include <skinnormal_vertex>
	#include <defaultnormal_vertex>
	#include <begin_vertex>
	#include <morphtarget_vertex>
	#include <skinning_vertex>
	#include <project_vertex>
	#include <logdepthbuf_vertex>
	#include <worldpos_vertex>
	#include <shadowmap_vertex>
	#include <fog_vertex>
}`,fy=`uniform vec3 color;
uniform float opacity;
#include <common>
#include <packing>
#include <fog_pars_fragment>
#include <bsdfs>
#include <lights_pars_begin>
#include <logdepthbuf_pars_fragment>
#include <shadowmap_pars_fragment>
#include <shadowmask_pars_fragment>
void main() {
	#include <logdepthbuf_fragment>
	gl_FragColor = vec4( color, opacity * ( 1.0 - getShadowMask() ) );
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
}`,py=`uniform float rotation;
uniform vec2 center;
#include <common>
#include <uv_pars_vertex>
#include <fog_pars_vertex>
#include <logdepthbuf_pars_vertex>
#include <clipping_planes_pars_vertex>
void main() {
	#include <uv_vertex>
	vec4 mvPosition = modelViewMatrix[ 3 ];
	vec2 scale = vec2( length( modelMatrix[ 0 ].xyz ), length( modelMatrix[ 1 ].xyz ) );
	#ifndef USE_SIZEATTENUATION
		bool isPerspective = isPerspectiveMatrix( projectionMatrix );
		if ( isPerspective ) scale *= - mvPosition.z;
	#endif
	vec2 alignedPosition = ( position.xy - ( center - vec2( 0.5 ) ) ) * scale;
	vec2 rotatedPosition;
	rotatedPosition.x = cos( rotation ) * alignedPosition.x - sin( rotation ) * alignedPosition.y;
	rotatedPosition.y = sin( rotation ) * alignedPosition.x + cos( rotation ) * alignedPosition.y;
	mvPosition.xy += rotatedPosition;
	gl_Position = projectionMatrix * mvPosition;
	#include <logdepthbuf_vertex>
	#include <clipping_planes_vertex>
	#include <fog_vertex>
}`,my=`uniform vec3 diffuse;
uniform float opacity;
#include <common>
#include <uv_pars_fragment>
#include <map_pars_fragment>
#include <alphamap_pars_fragment>
#include <alphatest_pars_fragment>
#include <alphahash_pars_fragment>
#include <fog_pars_fragment>
#include <logdepthbuf_pars_fragment>
#include <clipping_planes_pars_fragment>
void main() {
	vec4 diffuseColor = vec4( diffuse, opacity );
	#include <clipping_planes_fragment>
	vec3 outgoingLight = vec3( 0.0 );
	#include <logdepthbuf_fragment>
	#include <map_fragment>
	#include <alphamap_fragment>
	#include <alphatest_fragment>
	#include <alphahash_fragment>
	outgoingLight = diffuseColor.rgb;
	#include <opaque_fragment>
	#include <tonemapping_fragment>
	#include <colorspace_fragment>
	#include <fog_fragment>
}`,We={alphahash_fragment:Og,alphahash_pars_fragment:Bg,alphamap_fragment:kg,alphamap_pars_fragment:zg,alphatest_fragment:Hg,alphatest_pars_fragment:Gg,aomap_fragment:Vg,aomap_pars_fragment:Wg,batching_pars_vertex:Xg,batching_vertex:qg,begin_vertex:Yg,beginnormal_vertex:$g,bsdfs:jg,iridescence_fragment:Zg,bumpmap_pars_fragment:Kg,clipping_planes_fragment:Jg,clipping_planes_pars_fragment:Qg,clipping_planes_pars_vertex:e_,clipping_planes_vertex:t_,color_fragment:n_,color_pars_fragment:i_,color_pars_vertex:s_,color_vertex:r_,common:o_,cube_uv_reflection_fragment:a_,defaultnormal_vertex:c_,displacementmap_pars_vertex:l_,displacementmap_vertex:u_,emissivemap_fragment:h_,emissivemap_pars_fragment:d_,colorspace_fragment:f_,colorspace_pars_fragment:p_,envmap_fragment:m_,envmap_common_pars_fragment:g_,envmap_pars_fragment:__,envmap_pars_vertex:y_,envmap_physical_pars_fragment:w_,envmap_vertex:v_,fog_vertex:x_,fog_pars_vertex:S_,fog_fragment:M_,fog_pars_fragment:b_,gradientmap_pars_fragment:E_,lightmap_pars_fragment:T_,lights_lambert_fragment:A_,lights_lambert_pars_fragment:C_,lights_pars_begin:R_,lights_toon_fragment:P_,lights_toon_pars_fragment:L_,lights_phong_fragment:I_,lights_phong_pars_fragment:D_,lights_physical_fragment:N_,lights_physical_pars_fragment:U_,lights_fragment_begin:F_,lights_fragment_maps:O_,lights_fragment_end:B_,logdepthbuf_fragment:k_,logdepthbuf_pars_fragment:z_,logdepthbuf_pars_vertex:H_,logdepthbuf_vertex:G_,map_fragment:V_,map_pars_fragment:W_,map_particle_fragment:X_,map_particle_pars_fragment:q_,metalnessmap_fragment:Y_,metalnessmap_pars_fragment:$_,morphinstance_vertex:j_,morphcolor_vertex:Z_,morphnormal_vertex:K_,morphtarget_pars_vertex:J_,morphtarget_vertex:Q_,normal_fragment_begin:e0,normal_fragment_maps:t0,normal_pars_fragment:n0,normal_pars_vertex:i0,normal_vertex:s0,normalmap_pars_fragment:r0,clearcoat_normal_fragment_begin:o0,clearcoat_normal_fragment_maps:a0,clearcoat_pars_fragment:c0,iridescence_pars_fragment:l0,opaque_fragment:u0,packing:h0,premultiplied_alpha_fragment:d0,project_vertex:f0,dithering_fragment:p0,dithering_pars_fragment:m0,roughnessmap_fragment:g0,roughnessmap_pars_fragment:_0,shadowmap_pars_fragment:y0,shadowmap_pars_vertex:v0,shadowmap_vertex:x0,shadowmask_pars_fragment:S0,skinbase_vertex:M0,skinning_pars_vertex:b0,skinning_vertex:E0,skinnormal_vertex:T0,specularmap_fragment:A0,specularmap_pars_fragment:C0,tonemapping_fragment:R0,tonemapping_pars_fragment:w0,transmission_fragment:P0,transmission_pars_fragment:L0,uv_pars_fragment:I0,uv_pars_vertex:D0,uv_vertex:N0,worldpos_vertex:U0,background_vert:F0,background_frag:O0,backgroundCube_vert:B0,backgroundCube_frag:k0,cube_vert:z0,cube_frag:H0,depth_vert:G0,depth_frag:V0,distanceRGBA_vert:W0,distanceRGBA_frag:X0,equirect_vert:q0,equirect_frag:Y0,linedashed_vert:$0,linedashed_frag:j0,meshbasic_vert:Z0,meshbasic_frag:K0,meshlambert_vert:J0,meshlambert_frag:Q0,meshmatcap_vert:ey,meshmatcap_frag:ty,meshnormal_vert:ny,meshnormal_frag:iy,meshphong_vert:sy,meshphong_frag:ry,meshphysical_vert:oy,meshphysical_frag:ay,meshtoon_vert:cy,meshtoon_frag:ly,points_vert:uy,points_frag:hy,shadow_vert:dy,shadow_frag:fy,sprite_vert:py,sprite_frag:my},Me={common:{diffuse:{value:new Oe(16777215)},opacity:{value:1},map:{value:null},mapTransform:{value:new Ve},alphaMap:{value:null},alphaMapTransform:{value:new Ve},alphaTest:{value:0}},specularmap:{specularMap:{value:null},specularMapTransform:{value:new Ve}},envmap:{envMap:{value:null},envMapRotation:{value:new Ve},flipEnvMap:{value:-1},reflectivity:{value:1},ior:{value:1.5},refractionRatio:{value:.98}},aomap:{aoMap:{value:null},aoMapIntensity:{value:1},aoMapTransform:{value:new Ve}},lightmap:{lightMap:{value:null},lightMapIntensity:{value:1},lightMapTransform:{value:new Ve}},bumpmap:{bumpMap:{value:null},bumpMapTransform:{value:new Ve},bumpScale:{value:1}},normalmap:{normalMap:{value:null},normalMapTransform:{value:new Ve},normalScale:{value:new Ge(1,1)}},displacementmap:{displacementMap:{value:null},displacementMapTransform:{value:new Ve},displacementScale:{value:1},displacementBias:{value:0}},emissivemap:{emissiveMap:{value:null},emissiveMapTransform:{value:new Ve}},metalnessmap:{metalnessMap:{value:null},metalnessMapTransform:{value:new Ve}},roughnessmap:{roughnessMap:{value:null},roughnessMapTransform:{value:new Ve}},gradientmap:{gradientMap:{value:null}},fog:{fogDensity:{value:25e-5},fogNear:{value:1},fogFar:{value:2e3},fogColor:{value:new Oe(16777215)}},lights:{ambientLightColor:{value:[]},lightProbe:{value:[]},directionalLights:{value:[],properties:{direction:{},color:{}}},directionalLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},directionalShadowMap:{value:[]},directionalShadowMatrix:{value:[]},spotLights:{value:[],properties:{color:{},position:{},direction:{},distance:{},coneCos:{},penumbraCos:{},decay:{}}},spotLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{}}},spotLightMap:{value:[]},spotShadowMap:{value:[]},spotLightMatrix:{value:[]},pointLights:{value:[],properties:{color:{},position:{},decay:{},distance:{}}},pointLightShadows:{value:[],properties:{shadowIntensity:1,shadowBias:{},shadowNormalBias:{},shadowRadius:{},shadowMapSize:{},shadowCameraNear:{},shadowCameraFar:{}}},pointShadowMap:{value:[]},pointShadowMatrix:{value:[]},hemisphereLights:{value:[],properties:{direction:{},skyColor:{},groundColor:{}}},rectAreaLights:{value:[],properties:{color:{},position:{},width:{},height:{}}},ltc_1:{value:null},ltc_2:{value:null}},points:{diffuse:{value:new Oe(16777215)},opacity:{value:1},size:{value:1},scale:{value:1},map:{value:null},alphaMap:{value:null},alphaMapTransform:{value:new Ve},alphaTest:{value:0},uvTransform:{value:new Ve}},sprite:{diffuse:{value:new Oe(16777215)},opacity:{value:1},center:{value:new Ge(.5,.5)},rotation:{value:0},map:{value:null},mapTransform:{value:new Ve},alphaMap:{value:null},alphaMapTransform:{value:new Ve},alphaTest:{value:0}}},Gt={basic:{uniforms:Ft([Me.common,Me.specularmap,Me.envmap,Me.aomap,Me.lightmap,Me.fog]),vertexShader:We.meshbasic_vert,fragmentShader:We.meshbasic_frag},lambert:{uniforms:Ft([Me.common,Me.specularmap,Me.envmap,Me.aomap,Me.lightmap,Me.emissivemap,Me.bumpmap,Me.normalmap,Me.displacementmap,Me.fog,Me.lights,{emissive:{value:new Oe(0)}}]),vertexShader:We.meshlambert_vert,fragmentShader:We.meshlambert_frag},phong:{uniforms:Ft([Me.common,Me.specularmap,Me.envmap,Me.aomap,Me.lightmap,Me.emissivemap,Me.bumpmap,Me.normalmap,Me.displacementmap,Me.fog,Me.lights,{emissive:{value:new Oe(0)},specular:{value:new Oe(1118481)},shininess:{value:30}}]),vertexShader:We.meshphong_vert,fragmentShader:We.meshphong_frag},standard:{uniforms:Ft([Me.common,Me.envmap,Me.aomap,Me.lightmap,Me.emissivemap,Me.bumpmap,Me.normalmap,Me.displacementmap,Me.roughnessmap,Me.metalnessmap,Me.fog,Me.lights,{emissive:{value:new Oe(0)},roughness:{value:1},metalness:{value:0},envMapIntensity:{value:1}}]),vertexShader:We.meshphysical_vert,fragmentShader:We.meshphysical_frag},toon:{uniforms:Ft([Me.common,Me.aomap,Me.lightmap,Me.emissivemap,Me.bumpmap,Me.normalmap,Me.displacementmap,Me.gradientmap,Me.fog,Me.lights,{emissive:{value:new Oe(0)}}]),vertexShader:We.meshtoon_vert,fragmentShader:We.meshtoon_frag},matcap:{uniforms:Ft([Me.common,Me.bumpmap,Me.normalmap,Me.displacementmap,Me.fog,{matcap:{value:null}}]),vertexShader:We.meshmatcap_vert,fragmentShader:We.meshmatcap_frag},points:{uniforms:Ft([Me.points,Me.fog]),vertexShader:We.points_vert,fragmentShader:We.points_frag},dashed:{uniforms:Ft([Me.common,Me.fog,{scale:{value:1},dashSize:{value:1},totalSize:{value:2}}]),vertexShader:We.linedashed_vert,fragmentShader:We.linedashed_frag},depth:{uniforms:Ft([Me.common,Me.displacementmap]),vertexShader:We.depth_vert,fragmentShader:We.depth_frag},normal:{uniforms:Ft([Me.common,Me.bumpmap,Me.normalmap,Me.displacementmap,{opacity:{value:1}}]),vertexShader:We.meshnormal_vert,fragmentShader:We.meshnormal_frag},sprite:{uniforms:Ft([Me.sprite,Me.fog]),vertexShader:We.sprite_vert,fragmentShader:We.sprite_frag},background:{uniforms:{uvTransform:{value:new Ve},t2D:{value:null},backgroundIntensity:{value:1}},vertexShader:We.background_vert,fragmentShader:We.background_frag},backgroundCube:{uniforms:{envMap:{value:null},flipEnvMap:{value:-1},backgroundBlurriness:{value:0},backgroundIntensity:{value:1},backgroundRotation:{value:new Ve}},vertexShader:We.backgroundCube_vert,fragmentShader:We.backgroundCube_frag},cube:{uniforms:{tCube:{value:null},tFlip:{value:-1},opacity:{value:1}},vertexShader:We.cube_vert,fragmentShader:We.cube_frag},equirect:{uniforms:{tEquirect:{value:null}},vertexShader:We.equirect_vert,fragmentShader:We.equirect_frag},distanceRGBA:{uniforms:Ft([Me.common,Me.displacementmap,{referencePosition:{value:new B},nearDistance:{value:1},farDistance:{value:1e3}}]),vertexShader:We.distanceRGBA_vert,fragmentShader:We.distanceRGBA_frag},shadow:{uniforms:Ft([Me.lights,Me.fog,{color:{value:new Oe(0)},opacity:{value:1}}]),vertexShader:We.shadow_vert,fragmentShader:We.shadow_frag}};Gt.physical={uniforms:Ft([Gt.standard.uniforms,{clearcoat:{value:0},clearcoatMap:{value:null},clearcoatMapTransform:{value:new Ve},clearcoatNormalMap:{value:null},clearcoatNormalMapTransform:{value:new Ve},clearcoatNormalScale:{value:new Ge(1,1)},clearcoatRoughness:{value:0},clearcoatRoughnessMap:{value:null},clearcoatRoughnessMapTransform:{value:new Ve},dispersion:{value:0},iridescence:{value:0},iridescenceMap:{value:null},iridescenceMapTransform:{value:new Ve},iridescenceIOR:{value:1.3},iridescenceThicknessMinimum:{value:100},iridescenceThicknessMaximum:{value:400},iridescenceThicknessMap:{value:null},iridescenceThicknessMapTransform:{value:new Ve},sheen:{value:0},sheenColor:{value:new Oe(0)},sheenColorMap:{value:null},sheenColorMapTransform:{value:new Ve},sheenRoughness:{value:1},sheenRoughnessMap:{value:null},sheenRoughnessMapTransform:{value:new Ve},transmission:{value:0},transmissionMap:{value:null},transmissionMapTransform:{value:new Ve},transmissionSamplerSize:{value:new Ge},transmissionSamplerMap:{value:null},thickness:{value:0},thicknessMap:{value:null},thicknessMapTransform:{value:new Ve},attenuationDistance:{value:0},attenuationColor:{value:new Oe(0)},specularColor:{value:new Oe(1,1,1)},specularColorMap:{value:null},specularColorMapTransform:{value:new Ve},specularIntensity:{value:1},specularIntensityMap:{value:null},specularIntensityMapTransform:{value:new Ve},anisotropyVector:{value:new Ge},anisotropyMap:{value:null},anisotropyMapTransform:{value:new Ve}}]),vertexShader:We.meshphysical_vert,fragmentShader:We.meshphysical_frag};const Er={r:0,b:0,g:0},ui=new Sn,gy=new nt;function _y(i,e,t,n,s,r,o){const a=new Oe(0);let c=r===!0?0:1,l,d,u=null,h=0,f=null;function g(S){let y=S.isScene===!0?S.background:null;return y&&y.isTexture&&(y=(S.backgroundBlurriness>0?t:e).get(y)),y}function _(S){let y=!1;const A=g(S);A===null?p(a,c):A&&A.isColor&&(p(A,1),y=!0);const T=i.xr.getEnvironmentBlendMode();T==="additive"?n.buffers.color.setClear(0,0,0,1,o):T==="alpha-blend"&&n.buffers.color.setClear(0,0,0,0,o),(i.autoClear||y)&&(n.buffers.depth.setTest(!0),n.buffers.depth.setMask(!0),n.buffers.color.setMask(!0),i.clear(i.autoClearColor,i.autoClearDepth,i.autoClearStencil))}function m(S,y){const A=g(y);A&&(A.isCubeTexture||A.mapping===so)?(d===void 0&&(d=new Et(new Xs(1,1,1),new Mn({name:"BackgroundCubeMaterial",uniforms:cs(Gt.backgroundCube.uniforms),vertexShader:Gt.backgroundCube.vertexShader,fragmentShader:Gt.backgroundCube.fragmentShader,side:Bt,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),d.geometry.deleteAttribute("normal"),d.geometry.deleteAttribute("uv"),d.onBeforeRender=function(T,C,I){this.matrixWorld.copyPosition(I.matrixWorld)},Object.defineProperty(d.material,"envMap",{get:function(){return this.uniforms.envMap.value}}),s.update(d)),ui.copy(y.backgroundRotation),ui.x*=-1,ui.y*=-1,ui.z*=-1,A.isCubeTexture&&A.isRenderTargetTexture===!1&&(ui.y*=-1,ui.z*=-1),d.material.uniforms.envMap.value=A,d.material.uniforms.flipEnvMap.value=A.isCubeTexture&&A.isRenderTargetTexture===!1?-1:1,d.material.uniforms.backgroundBlurriness.value=y.backgroundBlurriness,d.material.uniforms.backgroundIntensity.value=y.backgroundIntensity,d.material.uniforms.backgroundRotation.value.setFromMatrix4(gy.makeRotationFromEuler(ui)),d.material.toneMapped=tt.getTransfer(A.colorSpace)!==ct,(u!==A||h!==A.version||f!==i.toneMapping)&&(d.material.needsUpdate=!0,u=A,h=A.version,f=i.toneMapping),d.layers.enableAll(),S.unshift(d,d.geometry,d.material,0,0,null)):A&&A.isTexture&&(l===void 0&&(l=new Et(new ls(2,2),new Mn({name:"BackgroundMaterial",uniforms:cs(Gt.background.uniforms),vertexShader:Gt.background.vertexShader,fragmentShader:Gt.background.fragmentShader,side:ti,depthTest:!1,depthWrite:!1,fog:!1,allowOverride:!1})),l.geometry.deleteAttribute("normal"),Object.defineProperty(l.material,"map",{get:function(){return this.uniforms.t2D.value}}),s.update(l)),l.material.uniforms.t2D.value=A,l.material.uniforms.backgroundIntensity.value=y.backgroundIntensity,l.material.toneMapped=tt.getTransfer(A.colorSpace)!==ct,A.matrixAutoUpdate===!0&&A.updateMatrix(),l.material.uniforms.uvTransform.value.copy(A.matrix),(u!==A||h!==A.version||f!==i.toneMapping)&&(l.material.needsUpdate=!0,u=A,h=A.version,f=i.toneMapping),l.layers.enableAll(),S.unshift(l,l.geometry,l.material,0,0,null))}function p(S,y){S.getRGB(Er,Yh(i)),n.buffers.color.setClear(Er.r,Er.g,Er.b,y,o)}function E(){d!==void 0&&(d.geometry.dispose(),d.material.dispose(),d=void 0),l!==void 0&&(l.geometry.dispose(),l.material.dispose(),l=void 0)}return{getClearColor:function(){return a},setClearColor:function(S,y=1){a.set(S),c=y,p(a,c)},getClearAlpha:function(){return c},setClearAlpha:function(S){c=S,p(a,c)},render:_,addToRenderList:m,dispose:E}}function yy(i,e){const t=i.getParameter(i.MAX_VERTEX_ATTRIBS),n={},s=h(null);let r=s,o=!1;function a(v,b,P,N,k){let K=!1;const Q=u(N,P,b);r!==Q&&(r=Q,l(r.object)),K=f(v,N,P,k),K&&g(v,N,P,k),k!==null&&e.update(k,i.ELEMENT_ARRAY_BUFFER),(K||o)&&(o=!1,y(v,b,P,N),k!==null&&i.bindBuffer(i.ELEMENT_ARRAY_BUFFER,e.get(k).buffer))}function c(){return i.createVertexArray()}function l(v){return i.bindVertexArray(v)}function d(v){return i.deleteVertexArray(v)}function u(v,b,P){const N=P.wireframe===!0;let k=n[v.id];k===void 0&&(k={},n[v.id]=k);let K=k[b.id];K===void 0&&(K={},k[b.id]=K);let Q=K[N];return Q===void 0&&(Q=h(c()),K[N]=Q),Q}function h(v){const b=[],P=[],N=[];for(let k=0;k<t;k++)b[k]=0,P[k]=0,N[k]=0;return{geometry:null,program:null,wireframe:!1,newAttributes:b,enabledAttributes:P,attributeDivisors:N,object:v,attributes:{},index:null}}function f(v,b,P,N){const k=r.attributes,K=b.attributes;let Q=0;const J=P.getAttributes();for(const z in J)if(J[z].location>=0){const w=k[z];let V=K[z];if(V===void 0&&(z==="instanceMatrix"&&v.instanceMatrix&&(V=v.instanceMatrix),z==="instanceColor"&&v.instanceColor&&(V=v.instanceColor)),w===void 0||w.attribute!==V||V&&w.data!==V.data)return!0;Q++}return r.attributesNum!==Q||r.index!==N}function g(v,b,P,N){const k={},K=b.attributes;let Q=0;const J=P.getAttributes();for(const z in J)if(J[z].location>=0){let w=K[z];w===void 0&&(z==="instanceMatrix"&&v.instanceMatrix&&(w=v.instanceMatrix),z==="instanceColor"&&v.instanceColor&&(w=v.instanceColor));const V={};V.attribute=w,w&&w.data&&(V.data=w.data),k[z]=V,Q++}r.attributes=k,r.attributesNum=Q,r.index=N}function _(){const v=r.newAttributes;for(let b=0,P=v.length;b<P;b++)v[b]=0}function m(v){p(v,0)}function p(v,b){const P=r.newAttributes,N=r.enabledAttributes,k=r.attributeDivisors;P[v]=1,N[v]===0&&(i.enableVertexAttribArray(v),N[v]=1),k[v]!==b&&(i.vertexAttribDivisor(v,b),k[v]=b)}function E(){const v=r.newAttributes,b=r.enabledAttributes;for(let P=0,N=b.length;P<N;P++)b[P]!==v[P]&&(i.disableVertexAttribArray(P),b[P]=0)}function S(v,b,P,N,k,K,Q){Q===!0?i.vertexAttribIPointer(v,b,P,k,K):i.vertexAttribPointer(v,b,P,N,k,K)}function y(v,b,P,N){_();const k=N.attributes,K=P.getAttributes(),Q=b.defaultAttributeValues;for(const J in K){const z=K[J];if(z.location>=0){let F=k[J];if(F===void 0&&(J==="instanceMatrix"&&v.instanceMatrix&&(F=v.instanceMatrix),J==="instanceColor"&&v.instanceColor&&(F=v.instanceColor)),F!==void 0){const w=F.normalized,V=F.itemSize,ee=e.get(F);if(ee===void 0)continue;const se=ee.buffer,X=ee.type,te=ee.bytesPerElement,fe=X===i.INT||X===i.UNSIGNED_INT||F.gpuType===Cc;if(F.isInterleavedBufferAttribute){const le=F.data,_e=le.stride,Te=F.offset;if(le.isInstancedInterleavedBuffer){for(let Se=0;Se<z.locationSize;Se++)p(z.location+Se,le.meshPerAttribute);v.isInstancedMesh!==!0&&N._maxInstanceCount===void 0&&(N._maxInstanceCount=le.meshPerAttribute*le.count)}else for(let Se=0;Se<z.locationSize;Se++)m(z.location+Se);i.bindBuffer(i.ARRAY_BUFFER,se);for(let Se=0;Se<z.locationSize;Se++)S(z.location+Se,V/z.locationSize,X,w,_e*te,(Te+V/z.locationSize*Se)*te,fe)}else{if(F.isInstancedBufferAttribute){for(let le=0;le<z.locationSize;le++)p(z.location+le,F.meshPerAttribute);v.isInstancedMesh!==!0&&N._maxInstanceCount===void 0&&(N._maxInstanceCount=F.meshPerAttribute*F.count)}else for(let le=0;le<z.locationSize;le++)m(z.location+le);i.bindBuffer(i.ARRAY_BUFFER,se);for(let le=0;le<z.locationSize;le++)S(z.location+le,V/z.locationSize,X,w,V*te,V/z.locationSize*le*te,fe)}}else if(Q!==void 0){const w=Q[J];if(w!==void 0)switch(w.length){case 2:i.vertexAttrib2fv(z.location,w);break;case 3:i.vertexAttrib3fv(z.location,w);break;case 4:i.vertexAttrib4fv(z.location,w);break;default:i.vertexAttrib1fv(z.location,w)}}}}E()}function A(){I();for(const v in n){const b=n[v];for(const P in b){const N=b[P];for(const k in N)d(N[k].object),delete N[k];delete b[P]}delete n[v]}}function T(v){if(n[v.id]===void 0)return;const b=n[v.id];for(const P in b){const N=b[P];for(const k in N)d(N[k].object),delete N[k];delete b[P]}delete n[v.id]}function C(v){for(const b in n){const P=n[b];if(P[v.id]===void 0)continue;const N=P[v.id];for(const k in N)d(N[k].object),delete N[k];delete P[v.id]}}function I(){x(),o=!0,r!==s&&(r=s,l(r.object))}function x(){s.geometry=null,s.program=null,s.wireframe=!1}return{setup:a,reset:I,resetDefaultState:x,dispose:A,releaseStatesOfGeometry:T,releaseStatesOfProgram:C,initAttributes:_,enableAttribute:m,disableUnusedAttributes:E}}function vy(i,e,t){let n;function s(l){n=l}function r(l,d){i.drawArrays(n,l,d),t.update(d,n,1)}function o(l,d,u){u!==0&&(i.drawArraysInstanced(n,l,d,u),t.update(d,n,u))}function a(l,d,u){if(u===0)return;e.get("WEBGL_multi_draw").multiDrawArraysWEBGL(n,l,0,d,0,u);let f=0;for(let g=0;g<u;g++)f+=d[g];t.update(f,n,1)}function c(l,d,u,h){if(u===0)return;const f=e.get("WEBGL_multi_draw");if(f===null)for(let g=0;g<l.length;g++)o(l[g],d[g],h[g]);else{f.multiDrawArraysInstancedWEBGL(n,l,0,d,0,h,0,u);let g=0;for(let _=0;_<u;_++)g+=d[_]*h[_];t.update(g,n,1)}}this.setMode=s,this.render=r,this.renderInstances=o,this.renderMultiDraw=a,this.renderMultiDrawInstances=c}function xy(i,e,t,n){let s;function r(){if(s!==void 0)return s;if(e.has("EXT_texture_filter_anisotropic")===!0){const C=e.get("EXT_texture_filter_anisotropic");s=i.getParameter(C.MAX_TEXTURE_MAX_ANISOTROPY_EXT)}else s=0;return s}function o(C){return!(C!==hn&&n.convert(C)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_FORMAT))}function a(C){const I=C===Ws&&(e.has("EXT_color_buffer_half_float")||e.has("EXT_color_buffer_float"));return!(C!==xn&&n.convert(C)!==i.getParameter(i.IMPLEMENTATION_COLOR_READ_TYPE)&&C!==_n&&!I)}function c(C){if(C==="highp"){if(i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.HIGH_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.HIGH_FLOAT).precision>0)return"highp";C="mediump"}return C==="mediump"&&i.getShaderPrecisionFormat(i.VERTEX_SHADER,i.MEDIUM_FLOAT).precision>0&&i.getShaderPrecisionFormat(i.FRAGMENT_SHADER,i.MEDIUM_FLOAT).precision>0?"mediump":"lowp"}let l=t.precision!==void 0?t.precision:"highp";const d=c(l);d!==l&&(console.warn("THREE.WebGLRenderer:",l,"not supported, using",d,"instead."),l=d);const u=t.logarithmicDepthBuffer===!0,h=t.reverseDepthBuffer===!0&&e.has("EXT_clip_control"),f=i.getParameter(i.MAX_TEXTURE_IMAGE_UNITS),g=i.getParameter(i.MAX_VERTEX_TEXTURE_IMAGE_UNITS),_=i.getParameter(i.MAX_TEXTURE_SIZE),m=i.getParameter(i.MAX_CUBE_MAP_TEXTURE_SIZE),p=i.getParameter(i.MAX_VERTEX_ATTRIBS),E=i.getParameter(i.MAX_VERTEX_UNIFORM_VECTORS),S=i.getParameter(i.MAX_VARYING_VECTORS),y=i.getParameter(i.MAX_FRAGMENT_UNIFORM_VECTORS),A=g>0,T=i.getParameter(i.MAX_SAMPLES);return{isWebGL2:!0,getMaxAnisotropy:r,getMaxPrecision:c,textureFormatReadable:o,textureTypeReadable:a,precision:l,logarithmicDepthBuffer:u,reverseDepthBuffer:h,maxTextures:f,maxVertexTextures:g,maxTextureSize:_,maxCubemapSize:m,maxAttributes:p,maxVertexUniforms:E,maxVaryings:S,maxFragmentUniforms:y,vertexTextures:A,maxSamples:T}}function Sy(i){const e=this;let t=null,n=0,s=!1,r=!1;const o=new Xn,a=new Ve,c={value:null,needsUpdate:!1};this.uniform=c,this.numPlanes=0,this.numIntersection=0,this.init=function(u,h){const f=u.length!==0||h||n!==0||s;return s=h,n=u.length,f},this.beginShadows=function(){r=!0,d(null)},this.endShadows=function(){r=!1},this.setGlobalState=function(u,h){t=d(u,h,0)},this.setState=function(u,h,f){const g=u.clippingPlanes,_=u.clipIntersection,m=u.clipShadows,p=i.get(u);if(!s||g===null||g.length===0||r&&!m)r?d(null):l();else{const E=r?0:n,S=E*4;let y=p.clippingState||null;c.value=y,y=d(g,h,S,f);for(let A=0;A!==S;++A)y[A]=t[A];p.clippingState=y,this.numIntersection=_?this.numPlanes:0,this.numPlanes+=E}};function l(){c.value!==t&&(c.value=t,c.needsUpdate=n>0),e.numPlanes=n,e.numIntersection=0}function d(u,h,f,g){const _=u!==null?u.length:0;let m=null;if(_!==0){if(m=c.value,g!==!0||m===null){const p=f+_*4,E=h.matrixWorldInverse;a.getNormalMatrix(E),(m===null||m.length<p)&&(m=new Float32Array(p));for(let S=0,y=f;S!==_;++S,y+=4)o.copy(u[S]).applyMatrix4(E,a),o.normal.toArray(m,y),m[y+3]=o.constant}c.value=m,c.needsUpdate=!0}return e.numPlanes=_,e.numIntersection=0,m}}function My(i){let e=new WeakMap;function t(o,a){return a===Oa?o.mapping=ss:a===Ba&&(o.mapping=rs),o}function n(o){if(o&&o.isTexture){const a=o.mapping;if(a===Oa||a===Ba)if(e.has(o)){const c=e.get(o).texture;return t(c,o.mapping)}else{const c=o.image;if(c&&c.height>0){const l=new mg(c.height);return l.fromEquirectangularTexture(i,o),e.set(o,l),o.addEventListener("dispose",s),t(l.texture,o.mapping)}else return null}}return o}function s(o){const a=o.target;a.removeEventListener("dispose",s);const c=e.get(a);c!==void 0&&(e.delete(a),c.dispose())}function r(){e=new WeakMap}return{get:n,dispose:r}}const $i=4,ou=[.125,.215,.35,.446,.526,.582],mi=20,Jo=new id,au=new Oe;let Qo=null,ea=0,ta=0,na=!1;const fi=(1+Math.sqrt(5))/2,Xi=1/fi,cu=[new B(-fi,Xi,0),new B(fi,Xi,0),new B(-Xi,0,fi),new B(Xi,0,fi),new B(0,fi,-Xi),new B(0,fi,Xi),new B(-1,1,-1),new B(1,1,-1),new B(-1,1,1),new B(1,1,1)],by=new B;class _c{constructor(e){this._renderer=e,this._pingPongRenderTarget=null,this._lodMax=0,this._cubeSize=0,this._lodPlanes=[],this._sizeLods=[],this._sigmas=[],this._blurMaterial=null,this._cubemapMaterial=null,this._equirectMaterial=null,this._compileMaterial(this._blurMaterial)}fromScene(e,t=0,n=.1,s=100,r={}){const{size:o=256,position:a=by}=r;Qo=this._renderer.getRenderTarget(),ea=this._renderer.getActiveCubeFace(),ta=this._renderer.getActiveMipmapLevel(),na=this._renderer.xr.enabled,this._renderer.xr.enabled=!1,this._setSize(o);const c=this._allocateTargets();return c.depthBuffer=!0,this._sceneToCubeUV(e,n,s,c,a),t>0&&this._blur(c,0,0,t),this._applyPMREM(c),this._cleanup(c),c}fromEquirectangular(e,t=null){return this._fromTexture(e,t)}fromCubemap(e,t=null){return this._fromTexture(e,t)}compileCubemapShader(){this._cubemapMaterial===null&&(this._cubemapMaterial=hu(),this._compileMaterial(this._cubemapMaterial))}compileEquirectangularShader(){this._equirectMaterial===null&&(this._equirectMaterial=uu(),this._compileMaterial(this._equirectMaterial))}dispose(){this._dispose(),this._cubemapMaterial!==null&&this._cubemapMaterial.dispose(),this._equirectMaterial!==null&&this._equirectMaterial.dispose()}_setSize(e){this._lodMax=Math.floor(Math.log2(e)),this._cubeSize=Math.pow(2,this._lodMax)}_dispose(){this._blurMaterial!==null&&this._blurMaterial.dispose(),this._pingPongRenderTarget!==null&&this._pingPongRenderTarget.dispose();for(let e=0;e<this._lodPlanes.length;e++)this._lodPlanes[e].dispose()}_cleanup(e){this._renderer.setRenderTarget(Qo,ea,ta),this._renderer.xr.enabled=na,e.scissorTest=!1,Tr(e,0,0,e.width,e.height)}_fromTexture(e,t){e.mapping===ss||e.mapping===rs?this._setSize(e.image.length===0?16:e.image[0].width||e.image[0].image.width):this._setSize(e.image.width/4),Qo=this._renderer.getRenderTarget(),ea=this._renderer.getActiveCubeFace(),ta=this._renderer.getActiveMipmapLevel(),na=this._renderer.xr.enabled,this._renderer.xr.enabled=!1;const n=t||this._allocateTargets();return this._textureToCubeUV(e,n),this._applyPMREM(n),this._cleanup(n),n}_allocateTargets(){const e=3*Math.max(this._cubeSize,112),t=4*this._cubeSize,n={magFilter:gn,minFilter:gn,generateMipmaps:!1,type:Ws,format:hn,colorSpace:os,depthBuffer:!1},s=lu(e,t,n);if(this._pingPongRenderTarget===null||this._pingPongRenderTarget.width!==e||this._pingPongRenderTarget.height!==t){this._pingPongRenderTarget!==null&&this._dispose(),this._pingPongRenderTarget=lu(e,t,n);const{_lodMax:r}=this;({sizeLods:this._sizeLods,lodPlanes:this._lodPlanes,sigmas:this._sigmas}=Ey(r)),this._blurMaterial=Ty(r,e,t)}return s}_compileMaterial(e){const t=new Et(this._lodPlanes[0],e);this._renderer.compile(t,Jo)}_sceneToCubeUV(e,t,n,s,r){const c=new Qt(90,1,t,n),l=[1,-1,1,1,1,1],d=[1,1,1,-1,-1,-1],u=this._renderer,h=u.autoClear,f=u.toneMapping;u.getClearColor(au),u.toneMapping=Jn,u.autoClear=!1;const g=new Si({name:"PMREM.Background",side:Bt,depthWrite:!1,depthTest:!1}),_=new Et(new Xs,g);let m=!1;const p=e.background;p?p.isColor&&(g.color.copy(p),e.background=null,m=!0):(g.color.copy(au),m=!0);for(let E=0;E<6;E++){const S=E%3;S===0?(c.up.set(0,l[E],0),c.position.set(r.x,r.y,r.z),c.lookAt(r.x+d[E],r.y,r.z)):S===1?(c.up.set(0,0,l[E]),c.position.set(r.x,r.y,r.z),c.lookAt(r.x,r.y+d[E],r.z)):(c.up.set(0,l[E],0),c.position.set(r.x,r.y,r.z),c.lookAt(r.x,r.y,r.z+d[E]));const y=this._cubeSize;Tr(s,S*y,E>2?y:0,y,y),u.setRenderTarget(s),m&&u.render(_,c),u.render(e,c)}_.geometry.dispose(),_.material.dispose(),u.toneMapping=f,u.autoClear=h,e.background=p}_textureToCubeUV(e,t){const n=this._renderer,s=e.mapping===ss||e.mapping===rs;s?(this._cubemapMaterial===null&&(this._cubemapMaterial=hu()),this._cubemapMaterial.uniforms.flipEnvMap.value=e.isRenderTargetTexture===!1?-1:1):this._equirectMaterial===null&&(this._equirectMaterial=uu());const r=s?this._cubemapMaterial:this._equirectMaterial,o=new Et(this._lodPlanes[0],r),a=r.uniforms;a.envMap.value=e;const c=this._cubeSize;Tr(t,0,0,3*c,2*c),n.setRenderTarget(t),n.render(o,Jo)}_applyPMREM(e){const t=this._renderer,n=t.autoClear;t.autoClear=!1;const s=this._lodPlanes.length;for(let r=1;r<s;r++){const o=Math.sqrt(this._sigmas[r]*this._sigmas[r]-this._sigmas[r-1]*this._sigmas[r-1]),a=cu[(s-r-1)%cu.length];this._blur(e,r-1,r,o,a)}t.autoClear=n}_blur(e,t,n,s,r){const o=this._pingPongRenderTarget;this._halfBlur(e,o,t,n,s,"latitudinal",r),this._halfBlur(o,e,n,n,s,"longitudinal",r)}_halfBlur(e,t,n,s,r,o,a){const c=this._renderer,l=this._blurMaterial;o!=="latitudinal"&&o!=="longitudinal"&&console.error("blur direction must be either latitudinal or longitudinal!");const d=3,u=new Et(this._lodPlanes[s],l),h=l.uniforms,f=this._sizeLods[n]-1,g=isFinite(r)?Math.PI/(2*f):2*Math.PI/(2*mi-1),_=r/g,m=isFinite(r)?1+Math.floor(d*_):mi;m>mi&&console.warn(`sigmaRadians, ${r}, is too large and will clip, as it requested ${m} samples when the maximum is set to ${mi}`);const p=[];let E=0;for(let C=0;C<mi;++C){const I=C/_,x=Math.exp(-I*I/2);p.push(x),C===0?E+=x:C<m&&(E+=2*x)}for(let C=0;C<p.length;C++)p[C]=p[C]/E;h.envMap.value=e.texture,h.samples.value=m,h.weights.value=p,h.latitudinal.value=o==="latitudinal",a&&(h.poleAxis.value=a);const{_lodMax:S}=this;h.dTheta.value=g,h.mipInt.value=S-n;const y=this._sizeLods[s],A=3*y*(s>S-$i?s-S+$i:0),T=4*(this._cubeSize-y);Tr(t,A,T,3*y,2*y),c.setRenderTarget(t),c.render(u,Jo)}}function Ey(i){const e=[],t=[],n=[];let s=i;const r=i-$i+1+ou.length;for(let o=0;o<r;o++){const a=Math.pow(2,s);t.push(a);let c=1/a;o>i-$i?c=ou[o-i+$i-1]:o===0&&(c=0),n.push(c);const l=1/(a-2),d=-l,u=1+l,h=[d,d,u,d,u,u,d,d,u,u,d,u],f=6,g=6,_=3,m=2,p=1,E=new Float32Array(_*g*f),S=new Float32Array(m*g*f),y=new Float32Array(p*g*f);for(let T=0;T<f;T++){const C=T%3*2/3-1,I=T>2?0:-1,x=[C,I,0,C+2/3,I,0,C+2/3,I+1,0,C,I,0,C+2/3,I+1,0,C,I+1,0];E.set(x,_*g*T),S.set(h,m*g*T);const v=[T,T,T,T,T,T];y.set(v,p*g*T)}const A=new ht;A.setAttribute("position",new gt(E,_)),A.setAttribute("uv",new gt(S,m)),A.setAttribute("faceIndex",new gt(y,p)),e.push(A),s>$i&&s--}return{lodPlanes:e,sizeLods:t,sigmas:n}}function lu(i,e,t){const n=new Ei(i,e,t);return n.texture.mapping=so,n.texture.name="PMREM.cubeUv",n.scissorTest=!0,n}function Tr(i,e,t,n,s){i.viewport.set(e,t,n,s),i.scissor.set(e,t,n,s)}function Ty(i,e,t){const n=new Float32Array(mi),s=new B(0,1,0);return new Mn({name:"SphericalGaussianBlur",defines:{n:mi,CUBEUV_TEXEL_WIDTH:1/e,CUBEUV_TEXEL_HEIGHT:1/t,CUBEUV_MAX_MIP:`${i}.0`},uniforms:{envMap:{value:null},samples:{value:1},weights:{value:n},latitudinal:{value:!1},dTheta:{value:0},mipInt:{value:0},poleAxis:{value:s}},vertexShader:zc(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			varying vec3 vOutputDirection;

			uniform sampler2D envMap;
			uniform int samples;
			uniform float weights[ n ];
			uniform bool latitudinal;
			uniform float dTheta;
			uniform float mipInt;
			uniform vec3 poleAxis;

			#define ENVMAP_TYPE_CUBE_UV
			#include <cube_uv_reflection_fragment>

			vec3 getSample( float theta, vec3 axis ) {

				float cosTheta = cos( theta );
				// Rodrigues' axis-angle rotation
				vec3 sampleDirection = vOutputDirection * cosTheta
					+ cross( axis, vOutputDirection ) * sin( theta )
					+ axis * dot( axis, vOutputDirection ) * ( 1.0 - cosTheta );

				return bilinearCubeUV( envMap, sampleDirection, mipInt );

			}

			void main() {

				vec3 axis = latitudinal ? poleAxis : cross( poleAxis, vOutputDirection );

				if ( all( equal( axis, vec3( 0.0 ) ) ) ) {

					axis = vec3( vOutputDirection.z, 0.0, - vOutputDirection.x );

				}

				axis = normalize( axis );

				gl_FragColor = vec4( 0.0, 0.0, 0.0, 1.0 );
				gl_FragColor.rgb += weights[ 0 ] * getSample( 0.0, axis );

				for ( int i = 1; i < n; i++ ) {

					if ( i >= samples ) {

						break;

					}

					float theta = dTheta * float( i );
					gl_FragColor.rgb += weights[ i ] * getSample( -1.0 * theta, axis );
					gl_FragColor.rgb += weights[ i ] * getSample( theta, axis );

				}

			}
		`,blending:Kn,depthTest:!1,depthWrite:!1})}function uu(){return new Mn({name:"EquirectangularToCubeUV",uniforms:{envMap:{value:null}},vertexShader:zc(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			varying vec3 vOutputDirection;

			uniform sampler2D envMap;

			#include <common>

			void main() {

				vec3 outputDirection = normalize( vOutputDirection );
				vec2 uv = equirectUv( outputDirection );

				gl_FragColor = vec4( texture2D ( envMap, uv ).rgb, 1.0 );

			}
		`,blending:Kn,depthTest:!1,depthWrite:!1})}function hu(){return new Mn({name:"CubemapToCubeUV",uniforms:{envMap:{value:null},flipEnvMap:{value:-1}},vertexShader:zc(),fragmentShader:`

			precision mediump float;
			precision mediump int;

			uniform float flipEnvMap;

			varying vec3 vOutputDirection;

			uniform samplerCube envMap;

			void main() {

				gl_FragColor = textureCube( envMap, vec3( flipEnvMap * vOutputDirection.x, vOutputDirection.yz ) );

			}
		`,blending:Kn,depthTest:!1,depthWrite:!1})}function zc(){return`

		precision mediump float;
		precision mediump int;

		attribute float faceIndex;

		varying vec3 vOutputDirection;

		// RH coordinate system; PMREM face-indexing convention
		vec3 getDirection( vec2 uv, float face ) {

			uv = 2.0 * uv - 1.0;

			vec3 direction = vec3( uv, 1.0 );

			if ( face == 0.0 ) {

				direction = direction.zyx; // ( 1, v, u ) pos x

			} else if ( face == 1.0 ) {

				direction = direction.xzy;
				direction.xz *= -1.0; // ( -u, 1, -v ) pos y

			} else if ( face == 2.0 ) {

				direction.x *= -1.0; // ( -u, v, 1 ) pos z

			} else if ( face == 3.0 ) {

				direction = direction.zyx;
				direction.xz *= -1.0; // ( -1, v, -u ) neg x

			} else if ( face == 4.0 ) {

				direction = direction.xzy;
				direction.xy *= -1.0; // ( -u, -1, v ) neg y

			} else if ( face == 5.0 ) {

				direction.z *= -1.0; // ( u, v, -1 ) neg z

			}

			return direction;

		}

		void main() {

			vOutputDirection = getDirection( uv, faceIndex );
			gl_Position = vec4( position, 1.0 );

		}
	`}function Ay(i){let e=new WeakMap,t=null;function n(a){if(a&&a.isTexture){const c=a.mapping,l=c===Oa||c===Ba,d=c===ss||c===rs;if(l||d){let u=e.get(a);const h=u!==void 0?u.texture.pmremVersion:0;if(a.isRenderTargetTexture&&a.pmremVersion!==h)return t===null&&(t=new _c(i)),u=l?t.fromEquirectangular(a,u):t.fromCubemap(a,u),u.texture.pmremVersion=a.pmremVersion,e.set(a,u),u.texture;if(u!==void 0)return u.texture;{const f=a.image;return l&&f&&f.height>0||d&&f&&s(f)?(t===null&&(t=new _c(i)),u=l?t.fromEquirectangular(a):t.fromCubemap(a),u.texture.pmremVersion=a.pmremVersion,e.set(a,u),a.addEventListener("dispose",r),u.texture):null}}}return a}function s(a){let c=0;const l=6;for(let d=0;d<l;d++)a[d]!==void 0&&c++;return c===l}function r(a){const c=a.target;c.removeEventListener("dispose",r);const l=e.get(c);l!==void 0&&(e.delete(c),l.dispose())}function o(){e=new WeakMap,t!==null&&(t.dispose(),t=null)}return{get:n,dispose:o}}function Cy(i){const e={};function t(n){if(e[n]!==void 0)return e[n];let s;switch(n){case"WEBGL_depth_texture":s=i.getExtension("WEBGL_depth_texture")||i.getExtension("MOZ_WEBGL_depth_texture")||i.getExtension("WEBKIT_WEBGL_depth_texture");break;case"EXT_texture_filter_anisotropic":s=i.getExtension("EXT_texture_filter_anisotropic")||i.getExtension("MOZ_EXT_texture_filter_anisotropic")||i.getExtension("WEBKIT_EXT_texture_filter_anisotropic");break;case"WEBGL_compressed_texture_s3tc":s=i.getExtension("WEBGL_compressed_texture_s3tc")||i.getExtension("MOZ_WEBGL_compressed_texture_s3tc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_s3tc");break;case"WEBGL_compressed_texture_pvrtc":s=i.getExtension("WEBGL_compressed_texture_pvrtc")||i.getExtension("WEBKIT_WEBGL_compressed_texture_pvrtc");break;default:s=i.getExtension(n)}return e[n]=s,s}return{has:function(n){return t(n)!==null},init:function(){t("EXT_color_buffer_float"),t("WEBGL_clip_cull_distance"),t("OES_texture_float_linear"),t("EXT_color_buffer_half_float"),t("WEBGL_multisampled_render_to_texture"),t("WEBGL_render_shared_exponent")},get:function(n){const s=t(n);return s===null&&Qi("THREE.WebGLRenderer: "+n+" extension not supported."),s}}}function Ry(i,e,t,n){const s={},r=new WeakMap;function o(u){const h=u.target;h.index!==null&&e.remove(h.index);for(const g in h.attributes)e.remove(h.attributes[g]);h.removeEventListener("dispose",o),delete s[h.id];const f=r.get(h);f&&(e.remove(f),r.delete(h)),n.releaseStatesOfGeometry(h),h.isInstancedBufferGeometry===!0&&delete h._maxInstanceCount,t.memory.geometries--}function a(u,h){return s[h.id]===!0||(h.addEventListener("dispose",o),s[h.id]=!0,t.memory.geometries++),h}function c(u){const h=u.attributes;for(const f in h)e.update(h[f],i.ARRAY_BUFFER)}function l(u){const h=[],f=u.index,g=u.attributes.position;let _=0;if(f!==null){const E=f.array;_=f.version;for(let S=0,y=E.length;S<y;S+=3){const A=E[S+0],T=E[S+1],C=E[S+2];h.push(A,T,T,C,C,A)}}else if(g!==void 0){const E=g.array;_=g.version;for(let S=0,y=E.length/3-1;S<y;S+=3){const A=S+0,T=S+1,C=S+2;h.push(A,T,T,C,C,A)}}else return;const m=new(Gh(h)?qh:Xh)(h,1);m.version=_;const p=r.get(u);p&&e.remove(p),r.set(u,m)}function d(u){const h=r.get(u);if(h){const f=u.index;f!==null&&h.version<f.version&&l(u)}else l(u);return r.get(u)}return{get:a,update:c,getWireframeAttribute:d}}function wy(i,e,t){let n;function s(h){n=h}let r,o;function a(h){r=h.type,o=h.bytesPerElement}function c(h,f){i.drawElements(n,f,r,h*o),t.update(f,n,1)}function l(h,f,g){g!==0&&(i.drawElementsInstanced(n,f,r,h*o,g),t.update(f,n,g))}function d(h,f,g){if(g===0)return;e.get("WEBGL_multi_draw").multiDrawElementsWEBGL(n,f,0,r,h,0,g);let m=0;for(let p=0;p<g;p++)m+=f[p];t.update(m,n,1)}function u(h,f,g,_){if(g===0)return;const m=e.get("WEBGL_multi_draw");if(m===null)for(let p=0;p<h.length;p++)l(h[p]/o,f[p],_[p]);else{m.multiDrawElementsInstancedWEBGL(n,f,0,r,h,0,_,0,g);let p=0;for(let E=0;E<g;E++)p+=f[E]*_[E];t.update(p,n,1)}}this.setMode=s,this.setIndex=a,this.render=c,this.renderInstances=l,this.renderMultiDraw=d,this.renderMultiDrawInstances=u}function Py(i){const e={geometries:0,textures:0},t={frame:0,calls:0,triangles:0,points:0,lines:0};function n(r,o,a){switch(t.calls++,o){case i.TRIANGLES:t.triangles+=a*(r/3);break;case i.LINES:t.lines+=a*(r/2);break;case i.LINE_STRIP:t.lines+=a*(r-1);break;case i.LINE_LOOP:t.lines+=a*r;break;case i.POINTS:t.points+=a*r;break;default:console.error("THREE.WebGLInfo: Unknown draw mode:",o);break}}function s(){t.calls=0,t.triangles=0,t.points=0,t.lines=0}return{memory:e,render:t,programs:null,autoReset:!0,reset:s,update:n}}function Ly(i,e,t){const n=new WeakMap,s=new lt;function r(o,a,c){const l=o.morphTargetInfluences,d=a.morphAttributes.position||a.morphAttributes.normal||a.morphAttributes.color,u=d!==void 0?d.length:0;let h=n.get(a);if(h===void 0||h.count!==u){let x=function(){C.dispose(),n.delete(a),a.removeEventListener("dispose",x)};h!==void 0&&h.texture.dispose();const f=a.morphAttributes.position!==void 0,g=a.morphAttributes.normal!==void 0,_=a.morphAttributes.color!==void 0,m=a.morphAttributes.position||[],p=a.morphAttributes.normal||[],E=a.morphAttributes.color||[];let S=0;f===!0&&(S=1),g===!0&&(S=2),_===!0&&(S=3);let y=a.attributes.position.count*S,A=1;y>e.maxTextureSize&&(A=Math.ceil(y/e.maxTextureSize),y=e.maxTextureSize);const T=new Float32Array(y*A*4*u),C=new Vh(T,y,A,u);C.type=_n,C.needsUpdate=!0;const I=S*4;for(let v=0;v<u;v++){const b=m[v],P=p[v],N=E[v],k=y*A*4*v;for(let K=0;K<b.count;K++){const Q=K*I;f===!0&&(s.fromBufferAttribute(b,K),T[k+Q+0]=s.x,T[k+Q+1]=s.y,T[k+Q+2]=s.z,T[k+Q+3]=0),g===!0&&(s.fromBufferAttribute(P,K),T[k+Q+4]=s.x,T[k+Q+5]=s.y,T[k+Q+6]=s.z,T[k+Q+7]=0),_===!0&&(s.fromBufferAttribute(N,K),T[k+Q+8]=s.x,T[k+Q+9]=s.y,T[k+Q+10]=s.z,T[k+Q+11]=N.itemSize===4?s.w:1)}}h={count:u,texture:C,size:new Ge(y,A)},n.set(a,h),a.addEventListener("dispose",x)}if(o.isInstancedMesh===!0&&o.morphTexture!==null)c.getUniforms().setValue(i,"morphTexture",o.morphTexture,t);else{let f=0;for(let _=0;_<l.length;_++)f+=l[_];const g=a.morphTargetsRelative?1:1-f;c.getUniforms().setValue(i,"morphTargetBaseInfluence",g),c.getUniforms().setValue(i,"morphTargetInfluences",l)}c.getUniforms().setValue(i,"morphTargetsTexture",h.texture,t),c.getUniforms().setValue(i,"morphTargetsTextureSize",h.size)}return{update:r}}function Iy(i,e,t,n){let s=new WeakMap;function r(c){const l=n.render.frame,d=c.geometry,u=e.get(c,d);if(s.get(u)!==l&&(e.update(u),s.set(u,l)),c.isInstancedMesh&&(c.hasEventListener("dispose",a)===!1&&c.addEventListener("dispose",a),s.get(c)!==l&&(t.update(c.instanceMatrix,i.ARRAY_BUFFER),c.instanceColor!==null&&t.update(c.instanceColor,i.ARRAY_BUFFER),s.set(c,l))),c.isSkinnedMesh){const h=c.skeleton;s.get(h)!==l&&(h.update(),s.set(h,l))}return u}function o(){s=new WeakMap}function a(c){const l=c.target;l.removeEventListener("dispose",a),t.remove(l.instanceMatrix),l.instanceColor!==null&&t.remove(l.instanceColor)}return{update:r,dispose:o}}const rd=new Dt,du=new td(1,1),od=new Vh,ad=new Qm,cd=new jh,fu=[],pu=[],mu=new Float32Array(16),gu=new Float32Array(9),_u=new Float32Array(4);function hs(i,e,t){const n=i[0];if(n<=0||n>0)return i;const s=e*t;let r=fu[s];if(r===void 0&&(r=new Float32Array(s),fu[s]=r),e!==0){n.toArray(r,0);for(let o=1,a=0;o!==e;++o)a+=t,i[o].toArray(r,a)}return r}function St(i,e){if(i.length!==e.length)return!1;for(let t=0,n=i.length;t<n;t++)if(i[t]!==e[t])return!1;return!0}function Mt(i,e){for(let t=0,n=e.length;t<n;t++)i[t]=e[t]}function co(i,e){let t=pu[e];t===void 0&&(t=new Int32Array(e),pu[e]=t);for(let n=0;n!==e;++n)t[n]=i.allocateTextureUnit();return t}function Dy(i,e){const t=this.cache;t[0]!==e&&(i.uniform1f(this.addr,e),t[0]=e)}function Ny(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2f(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if(St(t,e))return;i.uniform2fv(this.addr,e),Mt(t,e)}}function Uy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3f(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else if(e.r!==void 0)(t[0]!==e.r||t[1]!==e.g||t[2]!==e.b)&&(i.uniform3f(this.addr,e.r,e.g,e.b),t[0]=e.r,t[1]=e.g,t[2]=e.b);else{if(St(t,e))return;i.uniform3fv(this.addr,e),Mt(t,e)}}function Fy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4f(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if(St(t,e))return;i.uniform4fv(this.addr,e),Mt(t,e)}}function Oy(i,e){const t=this.cache,n=e.elements;if(n===void 0){if(St(t,e))return;i.uniformMatrix2fv(this.addr,!1,e),Mt(t,e)}else{if(St(t,n))return;_u.set(n),i.uniformMatrix2fv(this.addr,!1,_u),Mt(t,n)}}function By(i,e){const t=this.cache,n=e.elements;if(n===void 0){if(St(t,e))return;i.uniformMatrix3fv(this.addr,!1,e),Mt(t,e)}else{if(St(t,n))return;gu.set(n),i.uniformMatrix3fv(this.addr,!1,gu),Mt(t,n)}}function ky(i,e){const t=this.cache,n=e.elements;if(n===void 0){if(St(t,e))return;i.uniformMatrix4fv(this.addr,!1,e),Mt(t,e)}else{if(St(t,n))return;mu.set(n),i.uniformMatrix4fv(this.addr,!1,mu),Mt(t,n)}}function zy(i,e){const t=this.cache;t[0]!==e&&(i.uniform1i(this.addr,e),t[0]=e)}function Hy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2i(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if(St(t,e))return;i.uniform2iv(this.addr,e),Mt(t,e)}}function Gy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3i(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if(St(t,e))return;i.uniform3iv(this.addr,e),Mt(t,e)}}function Vy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4i(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if(St(t,e))return;i.uniform4iv(this.addr,e),Mt(t,e)}}function Wy(i,e){const t=this.cache;t[0]!==e&&(i.uniform1ui(this.addr,e),t[0]=e)}function Xy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y)&&(i.uniform2ui(this.addr,e.x,e.y),t[0]=e.x,t[1]=e.y);else{if(St(t,e))return;i.uniform2uiv(this.addr,e),Mt(t,e)}}function qy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z)&&(i.uniform3ui(this.addr,e.x,e.y,e.z),t[0]=e.x,t[1]=e.y,t[2]=e.z);else{if(St(t,e))return;i.uniform3uiv(this.addr,e),Mt(t,e)}}function Yy(i,e){const t=this.cache;if(e.x!==void 0)(t[0]!==e.x||t[1]!==e.y||t[2]!==e.z||t[3]!==e.w)&&(i.uniform4ui(this.addr,e.x,e.y,e.z,e.w),t[0]=e.x,t[1]=e.y,t[2]=e.z,t[3]=e.w);else{if(St(t,e))return;i.uniform4uiv(this.addr,e),Mt(t,e)}}function $y(i,e,t){const n=this.cache,s=t.allocateTextureUnit();n[0]!==s&&(i.uniform1i(this.addr,s),n[0]=s);let r;this.type===i.SAMPLER_2D_SHADOW?(du.compareFunction=Hh,r=du):r=rd,t.setTexture2D(e||r,s)}function jy(i,e,t){const n=this.cache,s=t.allocateTextureUnit();n[0]!==s&&(i.uniform1i(this.addr,s),n[0]=s),t.setTexture3D(e||ad,s)}function Zy(i,e,t){const n=this.cache,s=t.allocateTextureUnit();n[0]!==s&&(i.uniform1i(this.addr,s),n[0]=s),t.setTextureCube(e||cd,s)}function Ky(i,e,t){const n=this.cache,s=t.allocateTextureUnit();n[0]!==s&&(i.uniform1i(this.addr,s),n[0]=s),t.setTexture2DArray(e||od,s)}function Jy(i){switch(i){case 5126:return Dy;case 35664:return Ny;case 35665:return Uy;case 35666:return Fy;case 35674:return Oy;case 35675:return By;case 35676:return ky;case 5124:case 35670:return zy;case 35667:case 35671:return Hy;case 35668:case 35672:return Gy;case 35669:case 35673:return Vy;case 5125:return Wy;case 36294:return Xy;case 36295:return qy;case 36296:return Yy;case 35678:case 36198:case 36298:case 36306:case 35682:return $y;case 35679:case 36299:case 36307:return jy;case 35680:case 36300:case 36308:case 36293:return Zy;case 36289:case 36303:case 36311:case 36292:return Ky}}function Qy(i,e){i.uniform1fv(this.addr,e)}function ev(i,e){const t=hs(e,this.size,2);i.uniform2fv(this.addr,t)}function tv(i,e){const t=hs(e,this.size,3);i.uniform3fv(this.addr,t)}function nv(i,e){const t=hs(e,this.size,4);i.uniform4fv(this.addr,t)}function iv(i,e){const t=hs(e,this.size,4);i.uniformMatrix2fv(this.addr,!1,t)}function sv(i,e){const t=hs(e,this.size,9);i.uniformMatrix3fv(this.addr,!1,t)}function rv(i,e){const t=hs(e,this.size,16);i.uniformMatrix4fv(this.addr,!1,t)}function ov(i,e){i.uniform1iv(this.addr,e)}function av(i,e){i.uniform2iv(this.addr,e)}function cv(i,e){i.uniform3iv(this.addr,e)}function lv(i,e){i.uniform4iv(this.addr,e)}function uv(i,e){i.uniform1uiv(this.addr,e)}function hv(i,e){i.uniform2uiv(this.addr,e)}function dv(i,e){i.uniform3uiv(this.addr,e)}function fv(i,e){i.uniform4uiv(this.addr,e)}function pv(i,e,t){const n=this.cache,s=e.length,r=co(t,s);St(n,r)||(i.uniform1iv(this.addr,r),Mt(n,r));for(let o=0;o!==s;++o)t.setTexture2D(e[o]||rd,r[o])}function mv(i,e,t){const n=this.cache,s=e.length,r=co(t,s);St(n,r)||(i.uniform1iv(this.addr,r),Mt(n,r));for(let o=0;o!==s;++o)t.setTexture3D(e[o]||ad,r[o])}function gv(i,e,t){const n=this.cache,s=e.length,r=co(t,s);St(n,r)||(i.uniform1iv(this.addr,r),Mt(n,r));for(let o=0;o!==s;++o)t.setTextureCube(e[o]||cd,r[o])}function _v(i,e,t){const n=this.cache,s=e.length,r=co(t,s);St(n,r)||(i.uniform1iv(this.addr,r),Mt(n,r));for(let o=0;o!==s;++o)t.setTexture2DArray(e[o]||od,r[o])}function yv(i){switch(i){case 5126:return Qy;case 35664:return ev;case 35665:return tv;case 35666:return nv;case 35674:return iv;case 35675:return sv;case 35676:return rv;case 5124:case 35670:return ov;case 35667:case 35671:return av;case 35668:case 35672:return cv;case 35669:case 35673:return lv;case 5125:return uv;case 36294:return hv;case 36295:return dv;case 36296:return fv;case 35678:case 36198:case 36298:case 36306:case 35682:return pv;case 35679:case 36299:case 36307:return mv;case 35680:case 36300:case 36308:case 36293:return gv;case 36289:case 36303:case 36311:case 36292:return _v}}class vv{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.setValue=Jy(t.type)}}class xv{constructor(e,t,n){this.id=e,this.addr=n,this.cache=[],this.type=t.type,this.size=t.size,this.setValue=yv(t.type)}}class Sv{constructor(e){this.id=e,this.seq=[],this.map={}}setValue(e,t,n){const s=this.seq;for(let r=0,o=s.length;r!==o;++r){const a=s[r];a.setValue(e,t[a.id],n)}}}const ia=/(\w+)(\])?(\[|\.)?/g;function yu(i,e){i.seq.push(e),i.map[e.id]=e}function Mv(i,e,t){const n=i.name,s=n.length;for(ia.lastIndex=0;;){const r=ia.exec(n),o=ia.lastIndex;let a=r[1];const c=r[2]==="]",l=r[3];if(c&&(a=a|0),l===void 0||l==="["&&o+2===s){yu(t,l===void 0?new vv(a,i,e):new xv(a,i,e));break}else{let u=t.map[a];u===void 0&&(u=new Sv(a),yu(t,u)),t=u}}}class Hr{constructor(e,t){this.seq=[],this.map={};const n=e.getProgramParameter(t,e.ACTIVE_UNIFORMS);for(let s=0;s<n;++s){const r=e.getActiveUniform(t,s),o=e.getUniformLocation(t,r.name);Mv(r,o,this)}}setValue(e,t,n,s){const r=this.map[t];r!==void 0&&r.setValue(e,n,s)}setOptional(e,t,n){const s=t[n];s!==void 0&&this.setValue(e,n,s)}static upload(e,t,n,s){for(let r=0,o=t.length;r!==o;++r){const a=t[r],c=n[a.id];c.needsUpdate!==!1&&a.setValue(e,c.value,s)}}static seqWithValue(e,t){const n=[];for(let s=0,r=e.length;s!==r;++s){const o=e[s];o.id in t&&n.push(o)}return n}}function vu(i,e,t){const n=i.createShader(e);return i.shaderSource(n,t),i.compileShader(n),n}const bv=37297;let Ev=0;function Tv(i,e){const t=i.split(`
`),n=[],s=Math.max(e-6,0),r=Math.min(e+6,t.length);for(let o=s;o<r;o++){const a=o+1;n.push(`${a===e?">":" "} ${a}: ${t[o]}`)}return n.join(`
`)}const xu=new Ve;function Av(i){tt._getMatrix(xu,tt.workingColorSpace,i);const e=`mat3( ${xu.elements.map(t=>t.toFixed(4))} )`;switch(tt.getTransfer(i)){case Yr:return[e,"LinearTransferOETF"];case ct:return[e,"sRGBTransferOETF"];default:return console.warn("THREE.WebGLProgram: Unsupported color space: ",i),[e,"LinearTransferOETF"]}}function Su(i,e,t){const n=i.getShaderParameter(e,i.COMPILE_STATUS),s=i.getShaderInfoLog(e).trim();if(n&&s==="")return"";const r=/ERROR: 0:(\d+)/.exec(s);if(r){const o=parseInt(r[1]);return t.toUpperCase()+`

`+s+`

`+Tv(i.getShaderSource(e),o)}else return s}function Cv(i,e){const t=Av(e);return[`vec4 ${i}( vec4 value ) {`,`	return ${t[1]}( vec4( value.rgb * ${t[0]}, value.a ) );`,"}"].join(`
`)}function Rv(i,e){let t;switch(e){case hm:t="Linear";break;case dm:t="Reinhard";break;case fm:t="Cineon";break;case pm:t="ACESFilmic";break;case gm:t="AgX";break;case Lh:t="Neutral";break;case mm:t="Custom";break;default:console.warn("THREE.WebGLProgram: Unsupported toneMapping:",e),t="Linear"}return"vec3 "+i+"( vec3 color ) { return "+t+"ToneMapping( color ); }"}const Ar=new B;function wv(){tt.getLuminanceCoefficients(Ar);const i=Ar.x.toFixed(4),e=Ar.y.toFixed(4),t=Ar.z.toFixed(4);return["float luminance( const in vec3 rgb ) {",`	const vec3 weights = vec3( ${i}, ${e}, ${t} );`,"	return dot( weights, rgb );","}"].join(`
`)}function Pv(i){return[i.extensionClipCullDistance?"#extension GL_ANGLE_clip_cull_distance : require":"",i.extensionMultiDraw?"#extension GL_ANGLE_multi_draw : require":""].filter(ws).join(`
`)}function Lv(i){const e=[];for(const t in i){const n=i[t];n!==!1&&e.push("#define "+t+" "+n)}return e.join(`
`)}function Iv(i,e){const t={},n=i.getProgramParameter(e,i.ACTIVE_ATTRIBUTES);for(let s=0;s<n;s++){const r=i.getActiveAttrib(e,s),o=r.name;let a=1;r.type===i.FLOAT_MAT2&&(a=2),r.type===i.FLOAT_MAT3&&(a=3),r.type===i.FLOAT_MAT4&&(a=4),t[o]={type:r.type,location:i.getAttribLocation(e,o),locationSize:a}}return t}function ws(i){return i!==""}function Mu(i,e){const t=e.numSpotLightShadows+e.numSpotLightMaps-e.numSpotLightShadowsWithMaps;return i.replace(/NUM_DIR_LIGHTS/g,e.numDirLights).replace(/NUM_SPOT_LIGHTS/g,e.numSpotLights).replace(/NUM_SPOT_LIGHT_MAPS/g,e.numSpotLightMaps).replace(/NUM_SPOT_LIGHT_COORDS/g,t).replace(/NUM_RECT_AREA_LIGHTS/g,e.numRectAreaLights).replace(/NUM_POINT_LIGHTS/g,e.numPointLights).replace(/NUM_HEMI_LIGHTS/g,e.numHemiLights).replace(/NUM_DIR_LIGHT_SHADOWS/g,e.numDirLightShadows).replace(/NUM_SPOT_LIGHT_SHADOWS_WITH_MAPS/g,e.numSpotLightShadowsWithMaps).replace(/NUM_SPOT_LIGHT_SHADOWS/g,e.numSpotLightShadows).replace(/NUM_POINT_LIGHT_SHADOWS/g,e.numPointLightShadows)}function bu(i,e){return i.replace(/NUM_CLIPPING_PLANES/g,e.numClippingPlanes).replace(/UNION_CLIPPING_PLANES/g,e.numClippingPlanes-e.numClipIntersection)}const Dv=/^[ \t]*#include +<([\w\d./]+)>/gm;function yc(i){return i.replace(Dv,Uv)}const Nv=new Map;function Uv(i,e){let t=We[e];if(t===void 0){const n=Nv.get(e);if(n!==void 0)t=We[n],console.warn('THREE.WebGLRenderer: Shader chunk "%s" has been deprecated. Use "%s" instead.',e,n);else throw new Error("Can not resolve #include <"+e+">")}return yc(t)}const Fv=/#pragma unroll_loop_start\s+for\s*\(\s*int\s+i\s*=\s*(\d+)\s*;\s*i\s*<\s*(\d+)\s*;\s*i\s*\+\+\s*\)\s*{([\s\S]+?)}\s+#pragma unroll_loop_end/g;function Eu(i){return i.replace(Fv,Ov)}function Ov(i,e,t,n){let s="";for(let r=parseInt(e);r<parseInt(t);r++)s+=n.replace(/\[\s*i\s*\]/g,"[ "+r+" ]").replace(/UNROLLED_LOOP_INDEX/g,r);return s}function Tu(i){let e=`precision ${i.precision} float;
	precision ${i.precision} int;
	precision ${i.precision} sampler2D;
	precision ${i.precision} samplerCube;
	precision ${i.precision} sampler3D;
	precision ${i.precision} sampler2DArray;
	precision ${i.precision} sampler2DShadow;
	precision ${i.precision} samplerCubeShadow;
	precision ${i.precision} sampler2DArrayShadow;
	precision ${i.precision} isampler2D;
	precision ${i.precision} isampler3D;
	precision ${i.precision} isamplerCube;
	precision ${i.precision} isampler2DArray;
	precision ${i.precision} usampler2D;
	precision ${i.precision} usampler3D;
	precision ${i.precision} usamplerCube;
	precision ${i.precision} usampler2DArray;
	`;return i.precision==="highp"?e+=`
#define HIGH_PRECISION`:i.precision==="mediump"?e+=`
#define MEDIUM_PRECISION`:i.precision==="lowp"&&(e+=`
#define LOW_PRECISION`),e}function Bv(i){let e="SHADOWMAP_TYPE_BASIC";return i.shadowMapType===Rh?e="SHADOWMAP_TYPE_PCF":i.shadowMapType===Yp?e="SHADOWMAP_TYPE_PCF_SOFT":i.shadowMapType===Pn&&(e="SHADOWMAP_TYPE_VSM"),e}function kv(i){let e="ENVMAP_TYPE_CUBE";if(i.envMap)switch(i.envMapMode){case ss:case rs:e="ENVMAP_TYPE_CUBE";break;case so:e="ENVMAP_TYPE_CUBE_UV";break}return e}function zv(i){let e="ENVMAP_MODE_REFLECTION";if(i.envMap)switch(i.envMapMode){case rs:e="ENVMAP_MODE_REFRACTION";break}return e}function Hv(i){let e="ENVMAP_BLENDING_NONE";if(i.envMap)switch(i.combine){case Ph:e="ENVMAP_BLENDING_MULTIPLY";break;case lm:e="ENVMAP_BLENDING_MIX";break;case um:e="ENVMAP_BLENDING_ADD";break}return e}function Gv(i){const e=i.envMapCubeUVHeight;if(e===null)return null;const t=Math.log2(e)-2,n=1/e;return{texelWidth:1/(3*Math.max(Math.pow(2,t),7*16)),texelHeight:n,maxMip:t}}function Vv(i,e,t,n){const s=i.getContext(),r=t.defines;let o=t.vertexShader,a=t.fragmentShader;const c=Bv(t),l=kv(t),d=zv(t),u=Hv(t),h=Gv(t),f=Pv(t),g=Lv(r),_=s.createProgram();let m,p,E=t.glslVersion?"#version "+t.glslVersion+`
`:"";t.isRawShaderMaterial?(m=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,g].filter(ws).join(`
`),m.length>0&&(m+=`
`),p=["#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,g].filter(ws).join(`
`),p.length>0&&(p+=`
`)):(m=[Tu(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,g,t.extensionClipCullDistance?"#define USE_CLIP_DISTANCE":"",t.batching?"#define USE_BATCHING":"",t.batchingColor?"#define USE_BATCHING_COLOR":"",t.instancing?"#define USE_INSTANCING":"",t.instancingColor?"#define USE_INSTANCING_COLOR":"",t.instancingMorph?"#define USE_INSTANCING_MORPH":"",t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.map?"#define USE_MAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+d:"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.displacementMap?"#define USE_DISPLACEMENTMAP":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.mapUv?"#define MAP_UV "+t.mapUv:"",t.alphaMapUv?"#define ALPHAMAP_UV "+t.alphaMapUv:"",t.lightMapUv?"#define LIGHTMAP_UV "+t.lightMapUv:"",t.aoMapUv?"#define AOMAP_UV "+t.aoMapUv:"",t.emissiveMapUv?"#define EMISSIVEMAP_UV "+t.emissiveMapUv:"",t.bumpMapUv?"#define BUMPMAP_UV "+t.bumpMapUv:"",t.normalMapUv?"#define NORMALMAP_UV "+t.normalMapUv:"",t.displacementMapUv?"#define DISPLACEMENTMAP_UV "+t.displacementMapUv:"",t.metalnessMapUv?"#define METALNESSMAP_UV "+t.metalnessMapUv:"",t.roughnessMapUv?"#define ROUGHNESSMAP_UV "+t.roughnessMapUv:"",t.anisotropyMapUv?"#define ANISOTROPYMAP_UV "+t.anisotropyMapUv:"",t.clearcoatMapUv?"#define CLEARCOATMAP_UV "+t.clearcoatMapUv:"",t.clearcoatNormalMapUv?"#define CLEARCOAT_NORMALMAP_UV "+t.clearcoatNormalMapUv:"",t.clearcoatRoughnessMapUv?"#define CLEARCOAT_ROUGHNESSMAP_UV "+t.clearcoatRoughnessMapUv:"",t.iridescenceMapUv?"#define IRIDESCENCEMAP_UV "+t.iridescenceMapUv:"",t.iridescenceThicknessMapUv?"#define IRIDESCENCE_THICKNESSMAP_UV "+t.iridescenceThicknessMapUv:"",t.sheenColorMapUv?"#define SHEEN_COLORMAP_UV "+t.sheenColorMapUv:"",t.sheenRoughnessMapUv?"#define SHEEN_ROUGHNESSMAP_UV "+t.sheenRoughnessMapUv:"",t.specularMapUv?"#define SPECULARMAP_UV "+t.specularMapUv:"",t.specularColorMapUv?"#define SPECULAR_COLORMAP_UV "+t.specularColorMapUv:"",t.specularIntensityMapUv?"#define SPECULAR_INTENSITYMAP_UV "+t.specularIntensityMapUv:"",t.transmissionMapUv?"#define TRANSMISSIONMAP_UV "+t.transmissionMapUv:"",t.thicknessMapUv?"#define THICKNESSMAP_UV "+t.thicknessMapUv:"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.flatShading?"#define FLAT_SHADED":"",t.skinning?"#define USE_SKINNING":"",t.morphTargets?"#define USE_MORPHTARGETS":"",t.morphNormals&&t.flatShading===!1?"#define USE_MORPHNORMALS":"",t.morphColors?"#define USE_MORPHCOLORS":"",t.morphTargetsCount>0?"#define MORPHTARGETS_TEXTURE_STRIDE "+t.morphTextureStride:"",t.morphTargetsCount>0?"#define MORPHTARGETS_COUNT "+t.morphTargetsCount:"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+c:"",t.sizeAttenuation?"#define USE_SIZEATTENUATION":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.logarithmicDepthBuffer?"#define USE_LOGDEPTHBUF":"",t.reverseDepthBuffer?"#define USE_REVERSEDEPTHBUF":"","uniform mat4 modelMatrix;","uniform mat4 modelViewMatrix;","uniform mat4 projectionMatrix;","uniform mat4 viewMatrix;","uniform mat3 normalMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;","#ifdef USE_INSTANCING","	attribute mat4 instanceMatrix;","#endif","#ifdef USE_INSTANCING_COLOR","	attribute vec3 instanceColor;","#endif","#ifdef USE_INSTANCING_MORPH","	uniform sampler2D morphTexture;","#endif","attribute vec3 position;","attribute vec3 normal;","attribute vec2 uv;","#ifdef USE_UV1","	attribute vec2 uv1;","#endif","#ifdef USE_UV2","	attribute vec2 uv2;","#endif","#ifdef USE_UV3","	attribute vec2 uv3;","#endif","#ifdef USE_TANGENT","	attribute vec4 tangent;","#endif","#if defined( USE_COLOR_ALPHA )","	attribute vec4 color;","#elif defined( USE_COLOR )","	attribute vec3 color;","#endif","#ifdef USE_SKINNING","	attribute vec4 skinIndex;","	attribute vec4 skinWeight;","#endif",`
`].filter(ws).join(`
`),p=[Tu(t),"#define SHADER_TYPE "+t.shaderType,"#define SHADER_NAME "+t.shaderName,g,t.useFog&&t.fog?"#define USE_FOG":"",t.useFog&&t.fogExp2?"#define FOG_EXP2":"",t.alphaToCoverage?"#define ALPHA_TO_COVERAGE":"",t.map?"#define USE_MAP":"",t.matcap?"#define USE_MATCAP":"",t.envMap?"#define USE_ENVMAP":"",t.envMap?"#define "+l:"",t.envMap?"#define "+d:"",t.envMap?"#define "+u:"",h?"#define CUBEUV_TEXEL_WIDTH "+h.texelWidth:"",h?"#define CUBEUV_TEXEL_HEIGHT "+h.texelHeight:"",h?"#define CUBEUV_MAX_MIP "+h.maxMip+".0":"",t.lightMap?"#define USE_LIGHTMAP":"",t.aoMap?"#define USE_AOMAP":"",t.bumpMap?"#define USE_BUMPMAP":"",t.normalMap?"#define USE_NORMALMAP":"",t.normalMapObjectSpace?"#define USE_NORMALMAP_OBJECTSPACE":"",t.normalMapTangentSpace?"#define USE_NORMALMAP_TANGENTSPACE":"",t.emissiveMap?"#define USE_EMISSIVEMAP":"",t.anisotropy?"#define USE_ANISOTROPY":"",t.anisotropyMap?"#define USE_ANISOTROPYMAP":"",t.clearcoat?"#define USE_CLEARCOAT":"",t.clearcoatMap?"#define USE_CLEARCOATMAP":"",t.clearcoatRoughnessMap?"#define USE_CLEARCOAT_ROUGHNESSMAP":"",t.clearcoatNormalMap?"#define USE_CLEARCOAT_NORMALMAP":"",t.dispersion?"#define USE_DISPERSION":"",t.iridescence?"#define USE_IRIDESCENCE":"",t.iridescenceMap?"#define USE_IRIDESCENCEMAP":"",t.iridescenceThicknessMap?"#define USE_IRIDESCENCE_THICKNESSMAP":"",t.specularMap?"#define USE_SPECULARMAP":"",t.specularColorMap?"#define USE_SPECULAR_COLORMAP":"",t.specularIntensityMap?"#define USE_SPECULAR_INTENSITYMAP":"",t.roughnessMap?"#define USE_ROUGHNESSMAP":"",t.metalnessMap?"#define USE_METALNESSMAP":"",t.alphaMap?"#define USE_ALPHAMAP":"",t.alphaTest?"#define USE_ALPHATEST":"",t.alphaHash?"#define USE_ALPHAHASH":"",t.sheen?"#define USE_SHEEN":"",t.sheenColorMap?"#define USE_SHEEN_COLORMAP":"",t.sheenRoughnessMap?"#define USE_SHEEN_ROUGHNESSMAP":"",t.transmission?"#define USE_TRANSMISSION":"",t.transmissionMap?"#define USE_TRANSMISSIONMAP":"",t.thicknessMap?"#define USE_THICKNESSMAP":"",t.vertexTangents&&t.flatShading===!1?"#define USE_TANGENT":"",t.vertexColors||t.instancingColor||t.batchingColor?"#define USE_COLOR":"",t.vertexAlphas?"#define USE_COLOR_ALPHA":"",t.vertexUv1s?"#define USE_UV1":"",t.vertexUv2s?"#define USE_UV2":"",t.vertexUv3s?"#define USE_UV3":"",t.pointsUvs?"#define USE_POINTS_UV":"",t.gradientMap?"#define USE_GRADIENTMAP":"",t.flatShading?"#define FLAT_SHADED":"",t.doubleSided?"#define DOUBLE_SIDED":"",t.flipSided?"#define FLIP_SIDED":"",t.shadowMapEnabled?"#define USE_SHADOWMAP":"",t.shadowMapEnabled?"#define "+c:"",t.premultipliedAlpha?"#define PREMULTIPLIED_ALPHA":"",t.numLightProbes>0?"#define USE_LIGHT_PROBES":"",t.decodeVideoTexture?"#define DECODE_VIDEO_TEXTURE":"",t.decodeVideoTextureEmissive?"#define DECODE_VIDEO_TEXTURE_EMISSIVE":"",t.logarithmicDepthBuffer?"#define USE_LOGDEPTHBUF":"",t.reverseDepthBuffer?"#define USE_REVERSEDEPTHBUF":"","uniform mat4 viewMatrix;","uniform vec3 cameraPosition;","uniform bool isOrthographic;",t.toneMapping!==Jn?"#define TONE_MAPPING":"",t.toneMapping!==Jn?We.tonemapping_pars_fragment:"",t.toneMapping!==Jn?Rv("toneMapping",t.toneMapping):"",t.dithering?"#define DITHERING":"",t.opaque?"#define OPAQUE":"",We.colorspace_pars_fragment,Cv("linearToOutputTexel",t.outputColorSpace),wv(),t.useDepthPacking?"#define DEPTH_PACKING "+t.depthPacking:"",`
`].filter(ws).join(`
`)),o=yc(o),o=Mu(o,t),o=bu(o,t),a=yc(a),a=Mu(a,t),a=bu(a,t),o=Eu(o),a=Eu(a),t.isRawShaderMaterial!==!0&&(E=`#version 300 es
`,m=[f,"#define attribute in","#define varying out","#define texture2D texture"].join(`
`)+`
`+m,p=["#define varying in",t.glslVersion===El?"":"layout(location = 0) out highp vec4 pc_fragColor;",t.glslVersion===El?"":"#define gl_FragColor pc_fragColor","#define gl_FragDepthEXT gl_FragDepth","#define texture2D texture","#define textureCube texture","#define texture2DProj textureProj","#define texture2DLodEXT textureLod","#define texture2DProjLodEXT textureProjLod","#define textureCubeLodEXT textureLod","#define texture2DGradEXT textureGrad","#define texture2DProjGradEXT textureProjGrad","#define textureCubeGradEXT textureGrad"].join(`
`)+`
`+p);const S=E+m+o,y=E+p+a,A=vu(s,s.VERTEX_SHADER,S),T=vu(s,s.FRAGMENT_SHADER,y);s.attachShader(_,A),s.attachShader(_,T),t.index0AttributeName!==void 0?s.bindAttribLocation(_,0,t.index0AttributeName):t.morphTargets===!0&&s.bindAttribLocation(_,0,"position"),s.linkProgram(_);function C(b){if(i.debug.checkShaderErrors){const P=s.getProgramInfoLog(_).trim(),N=s.getShaderInfoLog(A).trim(),k=s.getShaderInfoLog(T).trim();let K=!0,Q=!0;if(s.getProgramParameter(_,s.LINK_STATUS)===!1)if(K=!1,typeof i.debug.onShaderError=="function")i.debug.onShaderError(s,_,A,T);else{const J=Su(s,A,"vertex"),z=Su(s,T,"fragment");console.error("THREE.WebGLProgram: Shader Error "+s.getError()+" - VALIDATE_STATUS "+s.getProgramParameter(_,s.VALIDATE_STATUS)+`

Material Name: `+b.name+`
Material Type: `+b.type+`

Program Info Log: `+P+`
`+J+`
`+z)}else P!==""?console.warn("THREE.WebGLProgram: Program Info Log:",P):(N===""||k==="")&&(Q=!1);Q&&(b.diagnostics={runnable:K,programLog:P,vertexShader:{log:N,prefix:m},fragmentShader:{log:k,prefix:p}})}s.deleteShader(A),s.deleteShader(T),I=new Hr(s,_),x=Iv(s,_)}let I;this.getUniforms=function(){return I===void 0&&C(this),I};let x;this.getAttributes=function(){return x===void 0&&C(this),x};let v=t.rendererExtensionParallelShaderCompile===!1;return this.isReady=function(){return v===!1&&(v=s.getProgramParameter(_,bv)),v},this.destroy=function(){n.releaseStatesOfProgram(this),s.deleteProgram(_),this.program=void 0},this.type=t.shaderType,this.name=t.shaderName,this.id=Ev++,this.cacheKey=e,this.usedTimes=1,this.program=_,this.vertexShader=A,this.fragmentShader=T,this}let Wv=0;class Xv{constructor(){this.shaderCache=new Map,this.materialCache=new Map}update(e){const t=e.vertexShader,n=e.fragmentShader,s=this._getShaderStage(t),r=this._getShaderStage(n),o=this._getShaderCacheForMaterial(e);return o.has(s)===!1&&(o.add(s),s.usedTimes++),o.has(r)===!1&&(o.add(r),r.usedTimes++),this}remove(e){const t=this.materialCache.get(e);for(const n of t)n.usedTimes--,n.usedTimes===0&&this.shaderCache.delete(n.code);return this.materialCache.delete(e),this}getVertexShaderID(e){return this._getShaderStage(e.vertexShader).id}getFragmentShaderID(e){return this._getShaderStage(e.fragmentShader).id}dispose(){this.shaderCache.clear(),this.materialCache.clear()}_getShaderCacheForMaterial(e){const t=this.materialCache;let n=t.get(e);return n===void 0&&(n=new Set,t.set(e,n)),n}_getShaderStage(e){const t=this.shaderCache;let n=t.get(e);return n===void 0&&(n=new qv(e),t.set(e,n)),n}}class qv{constructor(e){this.id=Wv++,this.code=e,this.usedTimes=0}}function Yv(i,e,t,n,s,r,o){const a=new Fc,c=new Xv,l=new Set,d=[],u=s.logarithmicDepthBuffer,h=s.vertexTextures;let f=s.precision;const g={MeshDepthMaterial:"depth",MeshDistanceMaterial:"distanceRGBA",MeshNormalMaterial:"normal",MeshBasicMaterial:"basic",MeshLambertMaterial:"lambert",MeshPhongMaterial:"phong",MeshToonMaterial:"toon",MeshStandardMaterial:"physical",MeshPhysicalMaterial:"physical",MeshMatcapMaterial:"matcap",LineBasicMaterial:"basic",LineDashedMaterial:"dashed",PointsMaterial:"points",ShadowMaterial:"shadow",SpriteMaterial:"sprite"};function _(x){return l.add(x),x===0?"uv":`uv${x}`}function m(x,v,b,P,N){const k=P.fog,K=N.geometry,Q=x.isMeshStandardMaterial?P.environment:null,J=(x.isMeshStandardMaterial?t:e).get(x.envMap||Q),z=J&&J.mapping===so?J.image.height:null,F=g[x.type];x.precision!==null&&(f=s.getMaxPrecision(x.precision),f!==x.precision&&console.warn("THREE.WebGLProgram.getParameters:",x.precision,"not supported, using",f,"instead."));const w=K.morphAttributes.position||K.morphAttributes.normal||K.morphAttributes.color,V=w!==void 0?w.length:0;let ee=0;K.morphAttributes.position!==void 0&&(ee=1),K.morphAttributes.normal!==void 0&&(ee=2),K.morphAttributes.color!==void 0&&(ee=3);let se,X,te,fe;if(F){const Je=Gt[F];se=Je.vertexShader,X=Je.fragmentShader}else se=x.vertexShader,X=x.fragmentShader,c.update(x),te=c.getVertexShaderID(x),fe=c.getFragmentShaderID(x);const le=i.getRenderTarget(),_e=i.state.buffers.depth.getReversed(),Te=N.isInstancedMesh===!0,Se=N.isBatchedMesh===!0,Ie=!!x.map,je=!!x.matcap,ze=!!J,O=!!x.aoMap,ut=!!x.lightMap,He=!!x.bumpMap,Xe=!!x.normalMap,Ce=!!x.displacementMap,qe=!!x.emissiveMap,q=!!x.metalnessMap,ae=!!x.roughnessMap,ve=x.anisotropy>0,L=x.clearcoat>0,M=x.dispersion>0,Y=x.iridescence>0,D=x.sheen>0,H=x.transmission>0,U=ve&&!!x.anisotropyMap,re=L&&!!x.clearcoatMap,ce=L&&!!x.clearcoatNormalMap,pe=L&&!!x.clearcoatRoughnessMap,W=Y&&!!x.iridescenceMap,$=Y&&!!x.iridescenceThicknessMap,oe=D&&!!x.sheenColorMap,xe=D&&!!x.sheenRoughnessMap,be=!!x.specularMap,me=!!x.specularColorMap,Le=!!x.specularIntensityMap,G=H&&!!x.transmissionMap,Ee=H&&!!x.thicknessMap,ge=!!x.gradientMap,de=!!x.alphaMap,he=x.alphaTest>0,ue=!!x.alphaHash,we=!!x.extensions;let Ue=Jn;x.toneMapped&&(le===null||le.isXRRenderTarget===!0)&&(Ue=i.toneMapping);const at={shaderID:F,shaderType:x.type,shaderName:x.name,vertexShader:se,fragmentShader:X,defines:x.defines,customVertexShaderID:te,customFragmentShaderID:fe,isRawShaderMaterial:x.isRawShaderMaterial===!0,glslVersion:x.glslVersion,precision:f,batching:Se,batchingColor:Se&&N._colorsTexture!==null,instancing:Te,instancingColor:Te&&N.instanceColor!==null,instancingMorph:Te&&N.morphTexture!==null,supportsVertexTextures:h,outputColorSpace:le===null?i.outputColorSpace:le.isXRRenderTarget===!0?le.texture.colorSpace:os,alphaToCoverage:!!x.alphaToCoverage,map:Ie,matcap:je,envMap:ze,envMapMode:ze&&J.mapping,envMapCubeUVHeight:z,aoMap:O,lightMap:ut,bumpMap:He,normalMap:Xe,displacementMap:h&&Ce,emissiveMap:qe,normalMapObjectSpace:Xe&&x.normalMapType===xm,normalMapTangentSpace:Xe&&x.normalMapType===zh,metalnessMap:q,roughnessMap:ae,anisotropy:ve,anisotropyMap:U,clearcoat:L,clearcoatMap:re,clearcoatNormalMap:ce,clearcoatRoughnessMap:pe,dispersion:M,iridescence:Y,iridescenceMap:W,iridescenceThicknessMap:$,sheen:D,sheenColorMap:oe,sheenRoughnessMap:xe,specularMap:be,specularColorMap:me,specularIntensityMap:Le,transmission:H,transmissionMap:G,thicknessMap:Ee,gradientMap:ge,opaque:x.transparent===!1&&x.blending===Ji&&x.alphaToCoverage===!1,alphaMap:de,alphaTest:he,alphaHash:ue,combine:x.combine,mapUv:Ie&&_(x.map.channel),aoMapUv:O&&_(x.aoMap.channel),lightMapUv:ut&&_(x.lightMap.channel),bumpMapUv:He&&_(x.bumpMap.channel),normalMapUv:Xe&&_(x.normalMap.channel),displacementMapUv:Ce&&_(x.displacementMap.channel),emissiveMapUv:qe&&_(x.emissiveMap.channel),metalnessMapUv:q&&_(x.metalnessMap.channel),roughnessMapUv:ae&&_(x.roughnessMap.channel),anisotropyMapUv:U&&_(x.anisotropyMap.channel),clearcoatMapUv:re&&_(x.clearcoatMap.channel),clearcoatNormalMapUv:ce&&_(x.clearcoatNormalMap.channel),clearcoatRoughnessMapUv:pe&&_(x.clearcoatRoughnessMap.channel),iridescenceMapUv:W&&_(x.iridescenceMap.channel),iridescenceThicknessMapUv:$&&_(x.iridescenceThicknessMap.channel),sheenColorMapUv:oe&&_(x.sheenColorMap.channel),sheenRoughnessMapUv:xe&&_(x.sheenRoughnessMap.channel),specularMapUv:be&&_(x.specularMap.channel),specularColorMapUv:me&&_(x.specularColorMap.channel),specularIntensityMapUv:Le&&_(x.specularIntensityMap.channel),transmissionMapUv:G&&_(x.transmissionMap.channel),thicknessMapUv:Ee&&_(x.thicknessMap.channel),alphaMapUv:de&&_(x.alphaMap.channel),vertexTangents:!!K.attributes.tangent&&(Xe||ve),vertexColors:x.vertexColors,vertexAlphas:x.vertexColors===!0&&!!K.attributes.color&&K.attributes.color.itemSize===4,pointsUvs:N.isPoints===!0&&!!K.attributes.uv&&(Ie||de),fog:!!k,useFog:x.fog===!0,fogExp2:!!k&&k.isFogExp2,flatShading:x.flatShading===!0,sizeAttenuation:x.sizeAttenuation===!0,logarithmicDepthBuffer:u,reverseDepthBuffer:_e,skinning:N.isSkinnedMesh===!0,morphTargets:K.morphAttributes.position!==void 0,morphNormals:K.morphAttributes.normal!==void 0,morphColors:K.morphAttributes.color!==void 0,morphTargetsCount:V,morphTextureStride:ee,numDirLights:v.directional.length,numPointLights:v.point.length,numSpotLights:v.spot.length,numSpotLightMaps:v.spotLightMap.length,numRectAreaLights:v.rectArea.length,numHemiLights:v.hemi.length,numDirLightShadows:v.directionalShadowMap.length,numPointLightShadows:v.pointShadowMap.length,numSpotLightShadows:v.spotShadowMap.length,numSpotLightShadowsWithMaps:v.numSpotLightShadowsWithMaps,numLightProbes:v.numLightProbes,numClippingPlanes:o.numPlanes,numClipIntersection:o.numIntersection,dithering:x.dithering,shadowMapEnabled:i.shadowMap.enabled&&b.length>0,shadowMapType:i.shadowMap.type,toneMapping:Ue,decodeVideoTexture:Ie&&x.map.isVideoTexture===!0&&tt.getTransfer(x.map.colorSpace)===ct,decodeVideoTextureEmissive:qe&&x.emissiveMap.isVideoTexture===!0&&tt.getTransfer(x.emissiveMap.colorSpace)===ct,premultipliedAlpha:x.premultipliedAlpha,doubleSided:x.side===ln,flipSided:x.side===Bt,useDepthPacking:x.depthPacking>=0,depthPacking:x.depthPacking||0,index0AttributeName:x.index0AttributeName,extensionClipCullDistance:we&&x.extensions.clipCullDistance===!0&&n.has("WEBGL_clip_cull_distance"),extensionMultiDraw:(we&&x.extensions.multiDraw===!0||Se)&&n.has("WEBGL_multi_draw"),rendererExtensionParallelShaderCompile:n.has("KHR_parallel_shader_compile"),customProgramCacheKey:x.customProgramCacheKey()};return at.vertexUv1s=l.has(1),at.vertexUv2s=l.has(2),at.vertexUv3s=l.has(3),l.clear(),at}function p(x){const v=[];if(x.shaderID?v.push(x.shaderID):(v.push(x.customVertexShaderID),v.push(x.customFragmentShaderID)),x.defines!==void 0)for(const b in x.defines)v.push(b),v.push(x.defines[b]);return x.isRawShaderMaterial===!1&&(E(v,x),S(v,x),v.push(i.outputColorSpace)),v.push(x.customProgramCacheKey),v.join()}function E(x,v){x.push(v.precision),x.push(v.outputColorSpace),x.push(v.envMapMode),x.push(v.envMapCubeUVHeight),x.push(v.mapUv),x.push(v.alphaMapUv),x.push(v.lightMapUv),x.push(v.aoMapUv),x.push(v.bumpMapUv),x.push(v.normalMapUv),x.push(v.displacementMapUv),x.push(v.emissiveMapUv),x.push(v.metalnessMapUv),x.push(v.roughnessMapUv),x.push(v.anisotropyMapUv),x.push(v.clearcoatMapUv),x.push(v.clearcoatNormalMapUv),x.push(v.clearcoatRoughnessMapUv),x.push(v.iridescenceMapUv),x.push(v.iridescenceThicknessMapUv),x.push(v.sheenColorMapUv),x.push(v.sheenRoughnessMapUv),x.push(v.specularMapUv),x.push(v.specularColorMapUv),x.push(v.specularIntensityMapUv),x.push(v.transmissionMapUv),x.push(v.thicknessMapUv),x.push(v.combine),x.push(v.fogExp2),x.push(v.sizeAttenuation),x.push(v.morphTargetsCount),x.push(v.morphAttributeCount),x.push(v.numDirLights),x.push(v.numPointLights),x.push(v.numSpotLights),x.push(v.numSpotLightMaps),x.push(v.numHemiLights),x.push(v.numRectAreaLights),x.push(v.numDirLightShadows),x.push(v.numPointLightShadows),x.push(v.numSpotLightShadows),x.push(v.numSpotLightShadowsWithMaps),x.push(v.numLightProbes),x.push(v.shadowMapType),x.push(v.toneMapping),x.push(v.numClippingPlanes),x.push(v.numClipIntersection),x.push(v.depthPacking)}function S(x,v){a.disableAll(),v.supportsVertexTextures&&a.enable(0),v.instancing&&a.enable(1),v.instancingColor&&a.enable(2),v.instancingMorph&&a.enable(3),v.matcap&&a.enable(4),v.envMap&&a.enable(5),v.normalMapObjectSpace&&a.enable(6),v.normalMapTangentSpace&&a.enable(7),v.clearcoat&&a.enable(8),v.iridescence&&a.enable(9),v.alphaTest&&a.enable(10),v.vertexColors&&a.enable(11),v.vertexAlphas&&a.enable(12),v.vertexUv1s&&a.enable(13),v.vertexUv2s&&a.enable(14),v.vertexUv3s&&a.enable(15),v.vertexTangents&&a.enable(16),v.anisotropy&&a.enable(17),v.alphaHash&&a.enable(18),v.batching&&a.enable(19),v.dispersion&&a.enable(20),v.batchingColor&&a.enable(21),x.push(a.mask),a.disableAll(),v.fog&&a.enable(0),v.useFog&&a.enable(1),v.flatShading&&a.enable(2),v.logarithmicDepthBuffer&&a.enable(3),v.reverseDepthBuffer&&a.enable(4),v.skinning&&a.enable(5),v.morphTargets&&a.enable(6),v.morphNormals&&a.enable(7),v.morphColors&&a.enable(8),v.premultipliedAlpha&&a.enable(9),v.shadowMapEnabled&&a.enable(10),v.doubleSided&&a.enable(11),v.flipSided&&a.enable(12),v.useDepthPacking&&a.enable(13),v.dithering&&a.enable(14),v.transmission&&a.enable(15),v.sheen&&a.enable(16),v.opaque&&a.enable(17),v.pointsUvs&&a.enable(18),v.decodeVideoTexture&&a.enable(19),v.decodeVideoTextureEmissive&&a.enable(20),v.alphaToCoverage&&a.enable(21),x.push(a.mask)}function y(x){const v=g[x.type];let b;if(v){const P=Gt[v];b=Oc.clone(P.uniforms)}else b=x.uniforms;return b}function A(x,v){let b;for(let P=0,N=d.length;P<N;P++){const k=d[P];if(k.cacheKey===v){b=k,++b.usedTimes;break}}return b===void 0&&(b=new Vv(i,v,x,r),d.push(b)),b}function T(x){if(--x.usedTimes===0){const v=d.indexOf(x);d[v]=d[d.length-1],d.pop(),x.destroy()}}function C(x){c.remove(x)}function I(){c.dispose()}return{getParameters:m,getProgramCacheKey:p,getUniforms:y,acquireProgram:A,releaseProgram:T,releaseShaderCache:C,programs:d,dispose:I}}function $v(){let i=new WeakMap;function e(o){return i.has(o)}function t(o){let a=i.get(o);return a===void 0&&(a={},i.set(o,a)),a}function n(o){i.delete(o)}function s(o,a,c){i.get(o)[a]=c}function r(){i=new WeakMap}return{has:e,get:t,remove:n,update:s,dispose:r}}function jv(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.material.id!==e.material.id?i.material.id-e.material.id:i.z!==e.z?i.z-e.z:i.id-e.id}function Au(i,e){return i.groupOrder!==e.groupOrder?i.groupOrder-e.groupOrder:i.renderOrder!==e.renderOrder?i.renderOrder-e.renderOrder:i.z!==e.z?e.z-i.z:i.id-e.id}function Cu(){const i=[];let e=0;const t=[],n=[],s=[];function r(){e=0,t.length=0,n.length=0,s.length=0}function o(u,h,f,g,_,m){let p=i[e];return p===void 0?(p={id:u.id,object:u,geometry:h,material:f,groupOrder:g,renderOrder:u.renderOrder,z:_,group:m},i[e]=p):(p.id=u.id,p.object=u,p.geometry=h,p.material=f,p.groupOrder=g,p.renderOrder=u.renderOrder,p.z=_,p.group=m),e++,p}function a(u,h,f,g,_,m){const p=o(u,h,f,g,_,m);f.transmission>0?n.push(p):f.transparent===!0?s.push(p):t.push(p)}function c(u,h,f,g,_,m){const p=o(u,h,f,g,_,m);f.transmission>0?n.unshift(p):f.transparent===!0?s.unshift(p):t.unshift(p)}function l(u,h){t.length>1&&t.sort(u||jv),n.length>1&&n.sort(h||Au),s.length>1&&s.sort(h||Au)}function d(){for(let u=e,h=i.length;u<h;u++){const f=i[u];if(f.id===null)break;f.id=null,f.object=null,f.geometry=null,f.material=null,f.group=null}}return{opaque:t,transmissive:n,transparent:s,init:r,push:a,unshift:c,finish:d,sort:l}}function Zv(){let i=new WeakMap;function e(n,s){const r=i.get(n);let o;return r===void 0?(o=new Cu,i.set(n,[o])):s>=r.length?(o=new Cu,r.push(o)):o=r[s],o}function t(){i=new WeakMap}return{get:e,dispose:t}}function Kv(){const i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={direction:new B,color:new Oe};break;case"SpotLight":t={position:new B,direction:new B,color:new Oe,distance:0,coneCos:0,penumbraCos:0,decay:0};break;case"PointLight":t={position:new B,color:new Oe,distance:0,decay:0};break;case"HemisphereLight":t={direction:new B,skyColor:new Oe,groundColor:new Oe};break;case"RectAreaLight":t={color:new Oe,position:new B,halfWidth:new B,halfHeight:new B};break}return i[e.id]=t,t}}}function Jv(){const i={};return{get:function(e){if(i[e.id]!==void 0)return i[e.id];let t;switch(e.type){case"DirectionalLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new Ge};break;case"SpotLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new Ge};break;case"PointLight":t={shadowIntensity:1,shadowBias:0,shadowNormalBias:0,shadowRadius:1,shadowMapSize:new Ge,shadowCameraNear:1,shadowCameraFar:1e3};break}return i[e.id]=t,t}}}let Qv=0;function ex(i,e){return(e.castShadow?2:0)-(i.castShadow?2:0)+(e.map?1:0)-(i.map?1:0)}function tx(i){const e=new Kv,t=Jv(),n={version:0,hash:{directionalLength:-1,pointLength:-1,spotLength:-1,rectAreaLength:-1,hemiLength:-1,numDirectionalShadows:-1,numPointShadows:-1,numSpotShadows:-1,numSpotMaps:-1,numLightProbes:-1},ambient:[0,0,0],probe:[],directional:[],directionalShadow:[],directionalShadowMap:[],directionalShadowMatrix:[],spot:[],spotLightMap:[],spotShadow:[],spotShadowMap:[],spotLightMatrix:[],rectArea:[],rectAreaLTC1:null,rectAreaLTC2:null,point:[],pointShadow:[],pointShadowMap:[],pointShadowMatrix:[],hemi:[],numSpotLightShadowsWithMaps:0,numLightProbes:0};for(let l=0;l<9;l++)n.probe.push(new B);const s=new B,r=new nt,o=new nt;function a(l){let d=0,u=0,h=0;for(let x=0;x<9;x++)n.probe[x].set(0,0,0);let f=0,g=0,_=0,m=0,p=0,E=0,S=0,y=0,A=0,T=0,C=0;l.sort(ex);for(let x=0,v=l.length;x<v;x++){const b=l[x],P=b.color,N=b.intensity,k=b.distance,K=b.shadow&&b.shadow.map?b.shadow.map.texture:null;if(b.isAmbientLight)d+=P.r*N,u+=P.g*N,h+=P.b*N;else if(b.isLightProbe){for(let Q=0;Q<9;Q++)n.probe[Q].addScaledVector(b.sh.coefficients[Q],N);C++}else if(b.isDirectionalLight){const Q=e.get(b);if(Q.color.copy(b.color).multiplyScalar(b.intensity),b.castShadow){const J=b.shadow,z=t.get(b);z.shadowIntensity=J.intensity,z.shadowBias=J.bias,z.shadowNormalBias=J.normalBias,z.shadowRadius=J.radius,z.shadowMapSize=J.mapSize,n.directionalShadow[f]=z,n.directionalShadowMap[f]=K,n.directionalShadowMatrix[f]=b.shadow.matrix,E++}n.directional[f]=Q,f++}else if(b.isSpotLight){const Q=e.get(b);Q.position.setFromMatrixPosition(b.matrixWorld),Q.color.copy(P).multiplyScalar(N),Q.distance=k,Q.coneCos=Math.cos(b.angle),Q.penumbraCos=Math.cos(b.angle*(1-b.penumbra)),Q.decay=b.decay,n.spot[_]=Q;const J=b.shadow;if(b.map&&(n.spotLightMap[A]=b.map,A++,J.updateMatrices(b),b.castShadow&&T++),n.spotLightMatrix[_]=J.matrix,b.castShadow){const z=t.get(b);z.shadowIntensity=J.intensity,z.shadowBias=J.bias,z.shadowNormalBias=J.normalBias,z.shadowRadius=J.radius,z.shadowMapSize=J.mapSize,n.spotShadow[_]=z,n.spotShadowMap[_]=K,y++}_++}else if(b.isRectAreaLight){const Q=e.get(b);Q.color.copy(P).multiplyScalar(N),Q.halfWidth.set(b.width*.5,0,0),Q.halfHeight.set(0,b.height*.5,0),n.rectArea[m]=Q,m++}else if(b.isPointLight){const Q=e.get(b);if(Q.color.copy(b.color).multiplyScalar(b.intensity),Q.distance=b.distance,Q.decay=b.decay,b.castShadow){const J=b.shadow,z=t.get(b);z.shadowIntensity=J.intensity,z.shadowBias=J.bias,z.shadowNormalBias=J.normalBias,z.shadowRadius=J.radius,z.shadowMapSize=J.mapSize,z.shadowCameraNear=J.camera.near,z.shadowCameraFar=J.camera.far,n.pointShadow[g]=z,n.pointShadowMap[g]=K,n.pointShadowMatrix[g]=b.shadow.matrix,S++}n.point[g]=Q,g++}else if(b.isHemisphereLight){const Q=e.get(b);Q.skyColor.copy(b.color).multiplyScalar(N),Q.groundColor.copy(b.groundColor).multiplyScalar(N),n.hemi[p]=Q,p++}}m>0&&(i.has("OES_texture_float_linear")===!0?(n.rectAreaLTC1=Me.LTC_FLOAT_1,n.rectAreaLTC2=Me.LTC_FLOAT_2):(n.rectAreaLTC1=Me.LTC_HALF_1,n.rectAreaLTC2=Me.LTC_HALF_2)),n.ambient[0]=d,n.ambient[1]=u,n.ambient[2]=h;const I=n.hash;(I.directionalLength!==f||I.pointLength!==g||I.spotLength!==_||I.rectAreaLength!==m||I.hemiLength!==p||I.numDirectionalShadows!==E||I.numPointShadows!==S||I.numSpotShadows!==y||I.numSpotMaps!==A||I.numLightProbes!==C)&&(n.directional.length=f,n.spot.length=_,n.rectArea.length=m,n.point.length=g,n.hemi.length=p,n.directionalShadow.length=E,n.directionalShadowMap.length=E,n.pointShadow.length=S,n.pointShadowMap.length=S,n.spotShadow.length=y,n.spotShadowMap.length=y,n.directionalShadowMatrix.length=E,n.pointShadowMatrix.length=S,n.spotLightMatrix.length=y+A-T,n.spotLightMap.length=A,n.numSpotLightShadowsWithMaps=T,n.numLightProbes=C,I.directionalLength=f,I.pointLength=g,I.spotLength=_,I.rectAreaLength=m,I.hemiLength=p,I.numDirectionalShadows=E,I.numPointShadows=S,I.numSpotShadows=y,I.numSpotMaps=A,I.numLightProbes=C,n.version=Qv++)}function c(l,d){let u=0,h=0,f=0,g=0,_=0;const m=d.matrixWorldInverse;for(let p=0,E=l.length;p<E;p++){const S=l[p];if(S.isDirectionalLight){const y=n.directional[u];y.direction.setFromMatrixPosition(S.matrixWorld),s.setFromMatrixPosition(S.target.matrixWorld),y.direction.sub(s),y.direction.transformDirection(m),u++}else if(S.isSpotLight){const y=n.spot[f];y.position.setFromMatrixPosition(S.matrixWorld),y.position.applyMatrix4(m),y.direction.setFromMatrixPosition(S.matrixWorld),s.setFromMatrixPosition(S.target.matrixWorld),y.direction.sub(s),y.direction.transformDirection(m),f++}else if(S.isRectAreaLight){const y=n.rectArea[g];y.position.setFromMatrixPosition(S.matrixWorld),y.position.applyMatrix4(m),o.identity(),r.copy(S.matrixWorld),r.premultiply(m),o.extractRotation(r),y.halfWidth.set(S.width*.5,0,0),y.halfHeight.set(0,S.height*.5,0),y.halfWidth.applyMatrix4(o),y.halfHeight.applyMatrix4(o),g++}else if(S.isPointLight){const y=n.point[h];y.position.setFromMatrixPosition(S.matrixWorld),y.position.applyMatrix4(m),h++}else if(S.isHemisphereLight){const y=n.hemi[_];y.direction.setFromMatrixPosition(S.matrixWorld),y.direction.transformDirection(m),_++}}}return{setup:a,setupView:c,state:n}}function Ru(i){const e=new tx(i),t=[],n=[];function s(d){l.camera=d,t.length=0,n.length=0}function r(d){t.push(d)}function o(d){n.push(d)}function a(){e.setup(t)}function c(d){e.setupView(t,d)}const l={lightsArray:t,shadowsArray:n,camera:null,lights:e,transmissionRenderTarget:{}};return{init:s,state:l,setupLights:a,setupLightsView:c,pushLight:r,pushShadow:o}}function nx(i){let e=new WeakMap;function t(s,r=0){const o=e.get(s);let a;return o===void 0?(a=new Ru(i),e.set(s,[a])):r>=o.length?(a=new Ru(i),o.push(a)):a=o[r],a}function n(){e=new WeakMap}return{get:t,dispose:n}}const ix=`void main() {
	gl_Position = vec4( position, 1.0 );
}`,sx=`uniform sampler2D shadow_pass;
uniform vec2 resolution;
uniform float radius;
#include <packing>
void main() {
	const float samples = float( VSM_SAMPLES );
	float mean = 0.0;
	float squared_mean = 0.0;
	float uvStride = samples <= 1.0 ? 0.0 : 2.0 / ( samples - 1.0 );
	float uvStart = samples <= 1.0 ? 0.0 : - 1.0;
	for ( float i = 0.0; i < samples; i ++ ) {
		float uvOffset = uvStart + i * uvStride;
		#ifdef HORIZONTAL_PASS
			vec2 distribution = unpackRGBATo2Half( texture2D( shadow_pass, ( gl_FragCoord.xy + vec2( uvOffset, 0.0 ) * radius ) / resolution ) );
			mean += distribution.x;
			squared_mean += distribution.y * distribution.y + distribution.x * distribution.x;
		#else
			float depth = unpackRGBAToDepth( texture2D( shadow_pass, ( gl_FragCoord.xy + vec2( 0.0, uvOffset ) * radius ) / resolution ) );
			mean += depth;
			squared_mean += depth * depth;
		#endif
	}
	mean = mean / samples;
	squared_mean = squared_mean / samples;
	float std_dev = sqrt( squared_mean - mean * mean );
	gl_FragColor = pack2HalfToRGBA( vec2( mean, std_dev ) );
}`;function rx(i,e,t){let n=new Bc;const s=new Ge,r=new Ge,o=new lt,a=new Tg({depthPacking:vm}),c=new Ag,l={},d=t.maxTextureSize,u={[ti]:Bt,[Bt]:ti,[ln]:ln},h=new Mn({defines:{VSM_SAMPLES:8},uniforms:{shadow_pass:{value:null},resolution:{value:new Ge},radius:{value:4}},vertexShader:ix,fragmentShader:sx}),f=h.clone();f.defines.HORIZONTAL_PASS=1;const g=new ht;g.setAttribute("position",new gt(new Float32Array([-1,-1,.5,3,-1,.5,-1,3,.5]),3));const _=new Et(g,h),m=this;this.enabled=!1,this.autoUpdate=!0,this.needsUpdate=!1,this.type=Rh;let p=this.type;this.render=function(T,C,I){if(m.enabled===!1||m.autoUpdate===!1&&m.needsUpdate===!1||T.length===0)return;const x=i.getRenderTarget(),v=i.getActiveCubeFace(),b=i.getActiveMipmapLevel(),P=i.state;P.setBlending(Kn),P.buffers.color.setClear(1,1,1,1),P.buffers.depth.setTest(!0),P.setScissorTest(!1);const N=p!==Pn&&this.type===Pn,k=p===Pn&&this.type!==Pn;for(let K=0,Q=T.length;K<Q;K++){const J=T[K],z=J.shadow;if(z===void 0){console.warn("THREE.WebGLShadowMap:",J,"has no shadow.");continue}if(z.autoUpdate===!1&&z.needsUpdate===!1)continue;s.copy(z.mapSize);const F=z.getFrameExtents();if(s.multiply(F),r.copy(z.mapSize),(s.x>d||s.y>d)&&(s.x>d&&(r.x=Math.floor(d/F.x),s.x=r.x*F.x,z.mapSize.x=r.x),s.y>d&&(r.y=Math.floor(d/F.y),s.y=r.y*F.y,z.mapSize.y=r.y)),z.map===null||N===!0||k===!0){const V=this.type!==Pn?{minFilter:jt,magFilter:jt}:{};z.map!==null&&z.map.dispose(),z.map=new Ei(s.x,s.y,V),z.map.texture.name=J.name+".shadowMap",z.camera.updateProjectionMatrix()}i.setRenderTarget(z.map),i.clear();const w=z.getViewportCount();for(let V=0;V<w;V++){const ee=z.getViewport(V);o.set(r.x*ee.x,r.y*ee.y,r.x*ee.z,r.y*ee.w),P.viewport(o),z.updateMatrices(J,V),n=z.getFrustum(),y(C,I,z.camera,J,this.type)}z.isPointLightShadow!==!0&&this.type===Pn&&E(z,I),z.needsUpdate=!1}p=this.type,m.needsUpdate=!1,i.setRenderTarget(x,v,b)};function E(T,C){const I=e.update(_);h.defines.VSM_SAMPLES!==T.blurSamples&&(h.defines.VSM_SAMPLES=T.blurSamples,f.defines.VSM_SAMPLES=T.blurSamples,h.needsUpdate=!0,f.needsUpdate=!0),T.mapPass===null&&(T.mapPass=new Ei(s.x,s.y)),h.uniforms.shadow_pass.value=T.map.texture,h.uniforms.resolution.value=T.mapSize,h.uniforms.radius.value=T.radius,i.setRenderTarget(T.mapPass),i.clear(),i.renderBufferDirect(C,null,I,h,_,null),f.uniforms.shadow_pass.value=T.mapPass.texture,f.uniforms.resolution.value=T.mapSize,f.uniforms.radius.value=T.radius,i.setRenderTarget(T.map),i.clear(),i.renderBufferDirect(C,null,I,f,_,null)}function S(T,C,I,x){let v=null;const b=I.isPointLight===!0?T.customDistanceMaterial:T.customDepthMaterial;if(b!==void 0)v=b;else if(v=I.isPointLight===!0?c:a,i.localClippingEnabled&&C.clipShadows===!0&&Array.isArray(C.clippingPlanes)&&C.clippingPlanes.length!==0||C.displacementMap&&C.displacementScale!==0||C.alphaMap&&C.alphaTest>0||C.map&&C.alphaTest>0||C.alphaToCoverage===!0){const P=v.uuid,N=C.uuid;let k=l[P];k===void 0&&(k={},l[P]=k);let K=k[N];K===void 0&&(K=v.clone(),k[N]=K,C.addEventListener("dispose",A)),v=K}if(v.visible=C.visible,v.wireframe=C.wireframe,x===Pn?v.side=C.shadowSide!==null?C.shadowSide:C.side:v.side=C.shadowSide!==null?C.shadowSide:u[C.side],v.alphaMap=C.alphaMap,v.alphaTest=C.alphaToCoverage===!0?.5:C.alphaTest,v.map=C.map,v.clipShadows=C.clipShadows,v.clippingPlanes=C.clippingPlanes,v.clipIntersection=C.clipIntersection,v.displacementMap=C.displacementMap,v.displacementScale=C.displacementScale,v.displacementBias=C.displacementBias,v.wireframeLinewidth=C.wireframeLinewidth,v.linewidth=C.linewidth,I.isPointLight===!0&&v.isMeshDistanceMaterial===!0){const P=i.properties.get(v);P.light=I}return v}function y(T,C,I,x,v){if(T.visible===!1)return;if(T.layers.test(C.layers)&&(T.isMesh||T.isLine||T.isPoints)&&(T.castShadow||T.receiveShadow&&v===Pn)&&(!T.frustumCulled||n.intersectsObject(T))){T.modelViewMatrix.multiplyMatrices(I.matrixWorldInverse,T.matrixWorld);const N=e.update(T),k=T.material;if(Array.isArray(k)){const K=N.groups;for(let Q=0,J=K.length;Q<J;Q++){const z=K[Q],F=k[z.materialIndex];if(F&&F.visible){const w=S(T,F,x,v);T.onBeforeShadow(i,T,C,I,N,w,z),i.renderBufferDirect(I,null,N,w,T,z),T.onAfterShadow(i,T,C,I,N,w,z)}}}else if(k.visible){const K=S(T,k,x,v);T.onBeforeShadow(i,T,C,I,N,K,null),i.renderBufferDirect(I,null,N,K,T,null),T.onAfterShadow(i,T,C,I,N,K,null)}}const P=T.children;for(let N=0,k=P.length;N<k;N++)y(P[N],C,I,x,v)}function A(T){T.target.removeEventListener("dispose",A);for(const I in l){const x=l[I],v=T.target.uuid;v in x&&(x[v].dispose(),delete x[v])}}}const ox={[Pa]:La,[Ia]:Ua,[Da]:Fa,[is]:Na,[La]:Pa,[Ua]:Ia,[Fa]:Da,[Na]:is};function ax(i,e){function t(){let G=!1;const Ee=new lt;let ge=null;const de=new lt(0,0,0,0);return{setMask:function(he){ge!==he&&!G&&(i.colorMask(he,he,he,he),ge=he)},setLocked:function(he){G=he},setClear:function(he,ue,we,Ue,at){at===!0&&(he*=Ue,ue*=Ue,we*=Ue),Ee.set(he,ue,we,Ue),de.equals(Ee)===!1&&(i.clearColor(he,ue,we,Ue),de.copy(Ee))},reset:function(){G=!1,ge=null,de.set(-1,0,0,0)}}}function n(){let G=!1,Ee=!1,ge=null,de=null,he=null;return{setReversed:function(ue){if(Ee!==ue){const we=e.get("EXT_clip_control");ue?we.clipControlEXT(we.LOWER_LEFT_EXT,we.ZERO_TO_ONE_EXT):we.clipControlEXT(we.LOWER_LEFT_EXT,we.NEGATIVE_ONE_TO_ONE_EXT),Ee=ue;const Ue=he;he=null,this.setClear(Ue)}},getReversed:function(){return Ee},setTest:function(ue){ue?le(i.DEPTH_TEST):_e(i.DEPTH_TEST)},setMask:function(ue){ge!==ue&&!G&&(i.depthMask(ue),ge=ue)},setFunc:function(ue){if(Ee&&(ue=ox[ue]),de!==ue){switch(ue){case Pa:i.depthFunc(i.NEVER);break;case La:i.depthFunc(i.ALWAYS);break;case Ia:i.depthFunc(i.LESS);break;case is:i.depthFunc(i.LEQUAL);break;case Da:i.depthFunc(i.EQUAL);break;case Na:i.depthFunc(i.GEQUAL);break;case Ua:i.depthFunc(i.GREATER);break;case Fa:i.depthFunc(i.NOTEQUAL);break;default:i.depthFunc(i.LEQUAL)}de=ue}},setLocked:function(ue){G=ue},setClear:function(ue){he!==ue&&(Ee&&(ue=1-ue),i.clearDepth(ue),he=ue)},reset:function(){G=!1,ge=null,de=null,he=null,Ee=!1}}}function s(){let G=!1,Ee=null,ge=null,de=null,he=null,ue=null,we=null,Ue=null,at=null;return{setTest:function(Je){G||(Je?le(i.STENCIL_TEST):_e(i.STENCIL_TEST))},setMask:function(Je){Ee!==Je&&!G&&(i.stencilMask(Je),Ee=Je)},setFunc:function(Je,nn,En){(ge!==Je||de!==nn||he!==En)&&(i.stencilFunc(Je,nn,En),ge=Je,de=nn,he=En)},setOp:function(Je,nn,En){(ue!==Je||we!==nn||Ue!==En)&&(i.stencilOp(Je,nn,En),ue=Je,we=nn,Ue=En)},setLocked:function(Je){G=Je},setClear:function(Je){at!==Je&&(i.clearStencil(Je),at=Je)},reset:function(){G=!1,Ee=null,ge=null,de=null,he=null,ue=null,we=null,Ue=null,at=null}}}const r=new t,o=new n,a=new s,c=new WeakMap,l=new WeakMap;let d={},u={},h=new WeakMap,f=[],g=null,_=!1,m=null,p=null,E=null,S=null,y=null,A=null,T=null,C=new Oe(0,0,0),I=0,x=!1,v=null,b=null,P=null,N=null,k=null;const K=i.getParameter(i.MAX_COMBINED_TEXTURE_IMAGE_UNITS);let Q=!1,J=0;const z=i.getParameter(i.VERSION);z.indexOf("WebGL")!==-1?(J=parseFloat(/^WebGL (\d)/.exec(z)[1]),Q=J>=1):z.indexOf("OpenGL ES")!==-1&&(J=parseFloat(/^OpenGL ES (\d)/.exec(z)[1]),Q=J>=2);let F=null,w={};const V=i.getParameter(i.SCISSOR_BOX),ee=i.getParameter(i.VIEWPORT),se=new lt().fromArray(V),X=new lt().fromArray(ee);function te(G,Ee,ge,de){const he=new Uint8Array(4),ue=i.createTexture();i.bindTexture(G,ue),i.texParameteri(G,i.TEXTURE_MIN_FILTER,i.NEAREST),i.texParameteri(G,i.TEXTURE_MAG_FILTER,i.NEAREST);for(let we=0;we<ge;we++)G===i.TEXTURE_3D||G===i.TEXTURE_2D_ARRAY?i.texImage3D(Ee,0,i.RGBA,1,1,de,0,i.RGBA,i.UNSIGNED_BYTE,he):i.texImage2D(Ee+we,0,i.RGBA,1,1,0,i.RGBA,i.UNSIGNED_BYTE,he);return ue}const fe={};fe[i.TEXTURE_2D]=te(i.TEXTURE_2D,i.TEXTURE_2D,1),fe[i.TEXTURE_CUBE_MAP]=te(i.TEXTURE_CUBE_MAP,i.TEXTURE_CUBE_MAP_POSITIVE_X,6),fe[i.TEXTURE_2D_ARRAY]=te(i.TEXTURE_2D_ARRAY,i.TEXTURE_2D_ARRAY,1,1),fe[i.TEXTURE_3D]=te(i.TEXTURE_3D,i.TEXTURE_3D,1,1),r.setClear(0,0,0,1),o.setClear(1),a.setClear(0),le(i.DEPTH_TEST),o.setFunc(is),He(!1),Xe(vl),le(i.CULL_FACE),O(Kn);function le(G){d[G]!==!0&&(i.enable(G),d[G]=!0)}function _e(G){d[G]!==!1&&(i.disable(G),d[G]=!1)}function Te(G,Ee){return u[G]!==Ee?(i.bindFramebuffer(G,Ee),u[G]=Ee,G===i.DRAW_FRAMEBUFFER&&(u[i.FRAMEBUFFER]=Ee),G===i.FRAMEBUFFER&&(u[i.DRAW_FRAMEBUFFER]=Ee),!0):!1}function Se(G,Ee){let ge=f,de=!1;if(G){ge=h.get(Ee),ge===void 0&&(ge=[],h.set(Ee,ge));const he=G.textures;if(ge.length!==he.length||ge[0]!==i.COLOR_ATTACHMENT0){for(let ue=0,we=he.length;ue<we;ue++)ge[ue]=i.COLOR_ATTACHMENT0+ue;ge.length=he.length,de=!0}}else ge[0]!==i.BACK&&(ge[0]=i.BACK,de=!0);de&&i.drawBuffers(ge)}function Ie(G){return g!==G?(i.useProgram(G),g=G,!0):!1}const je={[pi]:i.FUNC_ADD,[$p]:i.FUNC_SUBTRACT,[jp]:i.FUNC_REVERSE_SUBTRACT};je[Zp]=i.MIN,je[Kp]=i.MAX;const ze={[Aa]:i.ZERO,[Ca]:i.ONE,[Jp]:i.SRC_COLOR,[Ra]:i.SRC_ALPHA,[sm]:i.SRC_ALPHA_SATURATE,[nm]:i.DST_COLOR,[em]:i.DST_ALPHA,[Qp]:i.ONE_MINUS_SRC_COLOR,[wa]:i.ONE_MINUS_SRC_ALPHA,[im]:i.ONE_MINUS_DST_COLOR,[tm]:i.ONE_MINUS_DST_ALPHA,[rm]:i.CONSTANT_COLOR,[om]:i.ONE_MINUS_CONSTANT_COLOR,[am]:i.CONSTANT_ALPHA,[cm]:i.ONE_MINUS_CONSTANT_ALPHA};function O(G,Ee,ge,de,he,ue,we,Ue,at,Je){if(G===Kn){_===!0&&(_e(i.BLEND),_=!1);return}if(_===!1&&(le(i.BLEND),_=!0),G!==wh){if(G!==m||Je!==x){if((p!==pi||y!==pi)&&(i.blendEquation(i.FUNC_ADD),p=pi,y=pi),Je)switch(G){case Ji:i.blendFuncSeparate(i.ONE,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case xl:i.blendFunc(i.ONE,i.ONE);break;case Sl:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case Ml:i.blendFuncSeparate(i.ZERO,i.SRC_COLOR,i.ZERO,i.SRC_ALPHA);break;default:console.error("THREE.WebGLState: Invalid blending: ",G);break}else switch(G){case Ji:i.blendFuncSeparate(i.SRC_ALPHA,i.ONE_MINUS_SRC_ALPHA,i.ONE,i.ONE_MINUS_SRC_ALPHA);break;case xl:i.blendFunc(i.SRC_ALPHA,i.ONE);break;case Sl:i.blendFuncSeparate(i.ZERO,i.ONE_MINUS_SRC_COLOR,i.ZERO,i.ONE);break;case Ml:i.blendFunc(i.ZERO,i.SRC_COLOR);break;default:console.error("THREE.WebGLState: Invalid blending: ",G);break}E=null,S=null,A=null,T=null,C.set(0,0,0),I=0,m=G,x=Je}return}he=he||Ee,ue=ue||ge,we=we||de,(Ee!==p||he!==y)&&(i.blendEquationSeparate(je[Ee],je[he]),p=Ee,y=he),(ge!==E||de!==S||ue!==A||we!==T)&&(i.blendFuncSeparate(ze[ge],ze[de],ze[ue],ze[we]),E=ge,S=de,A=ue,T=we),(Ue.equals(C)===!1||at!==I)&&(i.blendColor(Ue.r,Ue.g,Ue.b,at),C.copy(Ue),I=at),m=G,x=!1}function ut(G,Ee){G.side===ln?_e(i.CULL_FACE):le(i.CULL_FACE);let ge=G.side===Bt;Ee&&(ge=!ge),He(ge),G.blending===Ji&&G.transparent===!1?O(Kn):O(G.blending,G.blendEquation,G.blendSrc,G.blendDst,G.blendEquationAlpha,G.blendSrcAlpha,G.blendDstAlpha,G.blendColor,G.blendAlpha,G.premultipliedAlpha),o.setFunc(G.depthFunc),o.setTest(G.depthTest),o.setMask(G.depthWrite),r.setMask(G.colorWrite);const de=G.stencilWrite;a.setTest(de),de&&(a.setMask(G.stencilWriteMask),a.setFunc(G.stencilFunc,G.stencilRef,G.stencilFuncMask),a.setOp(G.stencilFail,G.stencilZFail,G.stencilZPass)),qe(G.polygonOffset,G.polygonOffsetFactor,G.polygonOffsetUnits),G.alphaToCoverage===!0?le(i.SAMPLE_ALPHA_TO_COVERAGE):_e(i.SAMPLE_ALPHA_TO_COVERAGE)}function He(G){v!==G&&(G?i.frontFace(i.CW):i.frontFace(i.CCW),v=G)}function Xe(G){G!==Xp?(le(i.CULL_FACE),G!==b&&(G===vl?i.cullFace(i.BACK):G===qp?i.cullFace(i.FRONT):i.cullFace(i.FRONT_AND_BACK))):_e(i.CULL_FACE),b=G}function Ce(G){G!==P&&(Q&&i.lineWidth(G),P=G)}function qe(G,Ee,ge){G?(le(i.POLYGON_OFFSET_FILL),(N!==Ee||k!==ge)&&(i.polygonOffset(Ee,ge),N=Ee,k=ge)):_e(i.POLYGON_OFFSET_FILL)}function q(G){G?le(i.SCISSOR_TEST):_e(i.SCISSOR_TEST)}function ae(G){G===void 0&&(G=i.TEXTURE0+K-1),F!==G&&(i.activeTexture(G),F=G)}function ve(G,Ee,ge){ge===void 0&&(F===null?ge=i.TEXTURE0+K-1:ge=F);let de=w[ge];de===void 0&&(de={type:void 0,texture:void 0},w[ge]=de),(de.type!==G||de.texture!==Ee)&&(F!==ge&&(i.activeTexture(ge),F=ge),i.bindTexture(G,Ee||fe[G]),de.type=G,de.texture=Ee)}function L(){const G=w[F];G!==void 0&&G.type!==void 0&&(i.bindTexture(G.type,null),G.type=void 0,G.texture=void 0)}function M(){try{i.compressedTexImage2D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function Y(){try{i.compressedTexImage3D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function D(){try{i.texSubImage2D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function H(){try{i.texSubImage3D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function U(){try{i.compressedTexSubImage2D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function re(){try{i.compressedTexSubImage3D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function ce(){try{i.texStorage2D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function pe(){try{i.texStorage3D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function W(){try{i.texImage2D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function $(){try{i.texImage3D(...arguments)}catch(G){console.error("THREE.WebGLState:",G)}}function oe(G){se.equals(G)===!1&&(i.scissor(G.x,G.y,G.z,G.w),se.copy(G))}function xe(G){X.equals(G)===!1&&(i.viewport(G.x,G.y,G.z,G.w),X.copy(G))}function be(G,Ee){let ge=l.get(Ee);ge===void 0&&(ge=new WeakMap,l.set(Ee,ge));let de=ge.get(G);de===void 0&&(de=i.getUniformBlockIndex(Ee,G.name),ge.set(G,de))}function me(G,Ee){const de=l.get(Ee).get(G);c.get(Ee)!==de&&(i.uniformBlockBinding(Ee,de,G.__bindingPointIndex),c.set(Ee,de))}function Le(){i.disable(i.BLEND),i.disable(i.CULL_FACE),i.disable(i.DEPTH_TEST),i.disable(i.POLYGON_OFFSET_FILL),i.disable(i.SCISSOR_TEST),i.disable(i.STENCIL_TEST),i.disable(i.SAMPLE_ALPHA_TO_COVERAGE),i.blendEquation(i.FUNC_ADD),i.blendFunc(i.ONE,i.ZERO),i.blendFuncSeparate(i.ONE,i.ZERO,i.ONE,i.ZERO),i.blendColor(0,0,0,0),i.colorMask(!0,!0,!0,!0),i.clearColor(0,0,0,0),i.depthMask(!0),i.depthFunc(i.LESS),o.setReversed(!1),i.clearDepth(1),i.stencilMask(4294967295),i.stencilFunc(i.ALWAYS,0,4294967295),i.stencilOp(i.KEEP,i.KEEP,i.KEEP),i.clearStencil(0),i.cullFace(i.BACK),i.frontFace(i.CCW),i.polygonOffset(0,0),i.activeTexture(i.TEXTURE0),i.bindFramebuffer(i.FRAMEBUFFER,null),i.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),i.bindFramebuffer(i.READ_FRAMEBUFFER,null),i.useProgram(null),i.lineWidth(1),i.scissor(0,0,i.canvas.width,i.canvas.height),i.viewport(0,0,i.canvas.width,i.canvas.height),d={},F=null,w={},u={},h=new WeakMap,f=[],g=null,_=!1,m=null,p=null,E=null,S=null,y=null,A=null,T=null,C=new Oe(0,0,0),I=0,x=!1,v=null,b=null,P=null,N=null,k=null,se.set(0,0,i.canvas.width,i.canvas.height),X.set(0,0,i.canvas.width,i.canvas.height),r.reset(),o.reset(),a.reset()}return{buffers:{color:r,depth:o,stencil:a},enable:le,disable:_e,bindFramebuffer:Te,drawBuffers:Se,useProgram:Ie,setBlending:O,setMaterial:ut,setFlipSided:He,setCullFace:Xe,setLineWidth:Ce,setPolygonOffset:qe,setScissorTest:q,activeTexture:ae,bindTexture:ve,unbindTexture:L,compressedTexImage2D:M,compressedTexImage3D:Y,texImage2D:W,texImage3D:$,updateUBOMapping:be,uniformBlockBinding:me,texStorage2D:ce,texStorage3D:pe,texSubImage2D:D,texSubImage3D:H,compressedTexSubImage2D:U,compressedTexSubImage3D:re,scissor:oe,viewport:xe,reset:Le}}function cx(i,e,t,n,s,r,o){const a=e.has("WEBGL_multisampled_render_to_texture")?e.get("WEBGL_multisampled_render_to_texture"):null,c=typeof navigator>"u"?!1:/OculusBrowser/g.test(navigator.userAgent),l=new Ge,d=new WeakMap;let u;const h=new WeakMap;let f=!1;try{f=typeof OffscreenCanvas<"u"&&new OffscreenCanvas(1,1).getContext("2d")!==null}catch{}function g(L,M){return f?new OffscreenCanvas(L,M):jr("canvas")}function _(L,M,Y){let D=1;const H=ve(L);if((H.width>Y||H.height>Y)&&(D=Y/Math.max(H.width,H.height)),D<1)if(typeof HTMLImageElement<"u"&&L instanceof HTMLImageElement||typeof HTMLCanvasElement<"u"&&L instanceof HTMLCanvasElement||typeof ImageBitmap<"u"&&L instanceof ImageBitmap||typeof VideoFrame<"u"&&L instanceof VideoFrame){const U=Math.floor(D*H.width),re=Math.floor(D*H.height);u===void 0&&(u=g(U,re));const ce=M?g(U,re):u;return ce.width=U,ce.height=re,ce.getContext("2d").drawImage(L,0,0,U,re),console.warn("THREE.WebGLRenderer: Texture has been resized from ("+H.width+"x"+H.height+") to ("+U+"x"+re+")."),ce}else return"data"in L&&console.warn("THREE.WebGLRenderer: Image in DataTexture is too big ("+H.width+"x"+H.height+")."),L;return L}function m(L){return L.generateMipmaps}function p(L){i.generateMipmap(L)}function E(L){return L.isWebGLCubeRenderTarget?i.TEXTURE_CUBE_MAP:L.isWebGL3DRenderTarget?i.TEXTURE_3D:L.isWebGLArrayRenderTarget||L.isCompressedArrayTexture?i.TEXTURE_2D_ARRAY:i.TEXTURE_2D}function S(L,M,Y,D,H=!1){if(L!==null){if(i[L]!==void 0)return i[L];console.warn("THREE.WebGLRenderer: Attempt to use non-existing WebGL internal format '"+L+"'")}let U=M;if(M===i.RED&&(Y===i.FLOAT&&(U=i.R32F),Y===i.HALF_FLOAT&&(U=i.R16F),Y===i.UNSIGNED_BYTE&&(U=i.R8)),M===i.RED_INTEGER&&(Y===i.UNSIGNED_BYTE&&(U=i.R8UI),Y===i.UNSIGNED_SHORT&&(U=i.R16UI),Y===i.UNSIGNED_INT&&(U=i.R32UI),Y===i.BYTE&&(U=i.R8I),Y===i.SHORT&&(U=i.R16I),Y===i.INT&&(U=i.R32I)),M===i.RG&&(Y===i.FLOAT&&(U=i.RG32F),Y===i.HALF_FLOAT&&(U=i.RG16F),Y===i.UNSIGNED_BYTE&&(U=i.RG8)),M===i.RG_INTEGER&&(Y===i.UNSIGNED_BYTE&&(U=i.RG8UI),Y===i.UNSIGNED_SHORT&&(U=i.RG16UI),Y===i.UNSIGNED_INT&&(U=i.RG32UI),Y===i.BYTE&&(U=i.RG8I),Y===i.SHORT&&(U=i.RG16I),Y===i.INT&&(U=i.RG32I)),M===i.RGB_INTEGER&&(Y===i.UNSIGNED_BYTE&&(U=i.RGB8UI),Y===i.UNSIGNED_SHORT&&(U=i.RGB16UI),Y===i.UNSIGNED_INT&&(U=i.RGB32UI),Y===i.BYTE&&(U=i.RGB8I),Y===i.SHORT&&(U=i.RGB16I),Y===i.INT&&(U=i.RGB32I)),M===i.RGBA_INTEGER&&(Y===i.UNSIGNED_BYTE&&(U=i.RGBA8UI),Y===i.UNSIGNED_SHORT&&(U=i.RGBA16UI),Y===i.UNSIGNED_INT&&(U=i.RGBA32UI),Y===i.BYTE&&(U=i.RGBA8I),Y===i.SHORT&&(U=i.RGBA16I),Y===i.INT&&(U=i.RGBA32I)),M===i.RGB&&Y===i.UNSIGNED_INT_5_9_9_9_REV&&(U=i.RGB9_E5),M===i.RGBA){const re=H?Yr:tt.getTransfer(D);Y===i.FLOAT&&(U=i.RGBA32F),Y===i.HALF_FLOAT&&(U=i.RGBA16F),Y===i.UNSIGNED_BYTE&&(U=re===ct?i.SRGB8_ALPHA8:i.RGBA8),Y===i.UNSIGNED_SHORT_4_4_4_4&&(U=i.RGBA4),Y===i.UNSIGNED_SHORT_5_5_5_1&&(U=i.RGB5_A1)}return(U===i.R16F||U===i.R32F||U===i.RG16F||U===i.RG32F||U===i.RGBA16F||U===i.RGBA32F)&&e.get("EXT_color_buffer_float"),U}function y(L,M){let Y;return L?M===null||M===bi||M===Bs?Y=i.DEPTH24_STENCIL8:M===_n?Y=i.DEPTH32F_STENCIL8:M===Os&&(Y=i.DEPTH24_STENCIL8,console.warn("DepthTexture: 16 bit depth attachment is not supported with stencil. Using 24-bit attachment.")):M===null||M===bi||M===Bs?Y=i.DEPTH_COMPONENT24:M===_n?Y=i.DEPTH_COMPONENT32F:M===Os&&(Y=i.DEPTH_COMPONENT16),Y}function A(L,M){return m(L)===!0||L.isFramebufferTexture&&L.minFilter!==jt&&L.minFilter!==gn?Math.log2(Math.max(M.width,M.height))+1:L.mipmaps!==void 0&&L.mipmaps.length>0?L.mipmaps.length:L.isCompressedTexture&&Array.isArray(L.image)?M.mipmaps.length:1}function T(L){const M=L.target;M.removeEventListener("dispose",T),I(M),M.isVideoTexture&&d.delete(M)}function C(L){const M=L.target;M.removeEventListener("dispose",C),v(M)}function I(L){const M=n.get(L);if(M.__webglInit===void 0)return;const Y=L.source,D=h.get(Y);if(D){const H=D[M.__cacheKey];H.usedTimes--,H.usedTimes===0&&x(L),Object.keys(D).length===0&&h.delete(Y)}n.remove(L)}function x(L){const M=n.get(L);i.deleteTexture(M.__webglTexture);const Y=L.source,D=h.get(Y);delete D[M.__cacheKey],o.memory.textures--}function v(L){const M=n.get(L);if(L.depthTexture&&(L.depthTexture.dispose(),n.remove(L.depthTexture)),L.isWebGLCubeRenderTarget)for(let D=0;D<6;D++){if(Array.isArray(M.__webglFramebuffer[D]))for(let H=0;H<M.__webglFramebuffer[D].length;H++)i.deleteFramebuffer(M.__webglFramebuffer[D][H]);else i.deleteFramebuffer(M.__webglFramebuffer[D]);M.__webglDepthbuffer&&i.deleteRenderbuffer(M.__webglDepthbuffer[D])}else{if(Array.isArray(M.__webglFramebuffer))for(let D=0;D<M.__webglFramebuffer.length;D++)i.deleteFramebuffer(M.__webglFramebuffer[D]);else i.deleteFramebuffer(M.__webglFramebuffer);if(M.__webglDepthbuffer&&i.deleteRenderbuffer(M.__webglDepthbuffer),M.__webglMultisampledFramebuffer&&i.deleteFramebuffer(M.__webglMultisampledFramebuffer),M.__webglColorRenderbuffer)for(let D=0;D<M.__webglColorRenderbuffer.length;D++)M.__webglColorRenderbuffer[D]&&i.deleteRenderbuffer(M.__webglColorRenderbuffer[D]);M.__webglDepthRenderbuffer&&i.deleteRenderbuffer(M.__webglDepthRenderbuffer)}const Y=L.textures;for(let D=0,H=Y.length;D<H;D++){const U=n.get(Y[D]);U.__webglTexture&&(i.deleteTexture(U.__webglTexture),o.memory.textures--),n.remove(Y[D])}n.remove(L)}let b=0;function P(){b=0}function N(){const L=b;return L>=s.maxTextures&&console.warn("THREE.WebGLTextures: Trying to use "+L+" texture units while this GPU supports only "+s.maxTextures),b+=1,L}function k(L){const M=[];return M.push(L.wrapS),M.push(L.wrapT),M.push(L.wrapR||0),M.push(L.magFilter),M.push(L.minFilter),M.push(L.anisotropy),M.push(L.internalFormat),M.push(L.format),M.push(L.type),M.push(L.generateMipmaps),M.push(L.premultiplyAlpha),M.push(L.flipY),M.push(L.unpackAlignment),M.push(L.colorSpace),M.join()}function K(L,M){const Y=n.get(L);if(L.isVideoTexture&&q(L),L.isRenderTargetTexture===!1&&L.version>0&&Y.__version!==L.version){const D=L.image;if(D===null)console.warn("THREE.WebGLRenderer: Texture marked for update but no image data found.");else if(D.complete===!1)console.warn("THREE.WebGLRenderer: Texture marked for update but image is incomplete");else{fe(Y,L,M);return}}t.bindTexture(i.TEXTURE_2D,Y.__webglTexture,i.TEXTURE0+M)}function Q(L,M){const Y=n.get(L);if(L.version>0&&Y.__version!==L.version){fe(Y,L,M);return}t.bindTexture(i.TEXTURE_2D_ARRAY,Y.__webglTexture,i.TEXTURE0+M)}function J(L,M){const Y=n.get(L);if(L.version>0&&Y.__version!==L.version){fe(Y,L,M);return}t.bindTexture(i.TEXTURE_3D,Y.__webglTexture,i.TEXTURE0+M)}function z(L,M){const Y=n.get(L);if(L.version>0&&Y.__version!==L.version){le(Y,L,M);return}t.bindTexture(i.TEXTURE_CUBE_MAP,Y.__webglTexture,i.TEXTURE0+M)}const F={[ka]:i.REPEAT,[gi]:i.CLAMP_TO_EDGE,[za]:i.MIRRORED_REPEAT},w={[jt]:i.NEAREST,[_m]:i.NEAREST_MIPMAP_NEAREST,[Ks]:i.NEAREST_MIPMAP_LINEAR,[gn]:i.LINEAR,[To]:i.LINEAR_MIPMAP_NEAREST,[_i]:i.LINEAR_MIPMAP_LINEAR},V={[Sm]:i.NEVER,[Cm]:i.ALWAYS,[Mm]:i.LESS,[Hh]:i.LEQUAL,[bm]:i.EQUAL,[Am]:i.GEQUAL,[Em]:i.GREATER,[Tm]:i.NOTEQUAL};function ee(L,M){if(M.type===_n&&e.has("OES_texture_float_linear")===!1&&(M.magFilter===gn||M.magFilter===To||M.magFilter===Ks||M.magFilter===_i||M.minFilter===gn||M.minFilter===To||M.minFilter===Ks||M.minFilter===_i)&&console.warn("THREE.WebGLRenderer: Unable to use linear filtering with floating point textures. OES_texture_float_linear not supported on this device."),i.texParameteri(L,i.TEXTURE_WRAP_S,F[M.wrapS]),i.texParameteri(L,i.TEXTURE_WRAP_T,F[M.wrapT]),(L===i.TEXTURE_3D||L===i.TEXTURE_2D_ARRAY)&&i.texParameteri(L,i.TEXTURE_WRAP_R,F[M.wrapR]),i.texParameteri(L,i.TEXTURE_MAG_FILTER,w[M.magFilter]),i.texParameteri(L,i.TEXTURE_MIN_FILTER,w[M.minFilter]),M.compareFunction&&(i.texParameteri(L,i.TEXTURE_COMPARE_MODE,i.COMPARE_REF_TO_TEXTURE),i.texParameteri(L,i.TEXTURE_COMPARE_FUNC,V[M.compareFunction])),e.has("EXT_texture_filter_anisotropic")===!0){if(M.magFilter===jt||M.minFilter!==Ks&&M.minFilter!==_i||M.type===_n&&e.has("OES_texture_float_linear")===!1)return;if(M.anisotropy>1||n.get(M).__currentAnisotropy){const Y=e.get("EXT_texture_filter_anisotropic");i.texParameterf(L,Y.TEXTURE_MAX_ANISOTROPY_EXT,Math.min(M.anisotropy,s.getMaxAnisotropy())),n.get(M).__currentAnisotropy=M.anisotropy}}}function se(L,M){let Y=!1;L.__webglInit===void 0&&(L.__webglInit=!0,M.addEventListener("dispose",T));const D=M.source;let H=h.get(D);H===void 0&&(H={},h.set(D,H));const U=k(M);if(U!==L.__cacheKey){H[U]===void 0&&(H[U]={texture:i.createTexture(),usedTimes:0},o.memory.textures++,Y=!0),H[U].usedTimes++;const re=H[L.__cacheKey];re!==void 0&&(H[L.__cacheKey].usedTimes--,re.usedTimes===0&&x(M)),L.__cacheKey=U,L.__webglTexture=H[U].texture}return Y}function X(L,M,Y){return Math.floor(Math.floor(L/Y)/M)}function te(L,M,Y,D){const U=L.updateRanges;if(U.length===0)t.texSubImage2D(i.TEXTURE_2D,0,0,0,M.width,M.height,Y,D,M.data);else{U.sort(($,oe)=>$.start-oe.start);let re=0;for(let $=1;$<U.length;$++){const oe=U[re],xe=U[$],be=oe.start+oe.count,me=X(xe.start,M.width,4),Le=X(oe.start,M.width,4);xe.start<=be+1&&me===Le&&X(xe.start+xe.count-1,M.width,4)===me?oe.count=Math.max(oe.count,xe.start+xe.count-oe.start):(++re,U[re]=xe)}U.length=re+1;const ce=i.getParameter(i.UNPACK_ROW_LENGTH),pe=i.getParameter(i.UNPACK_SKIP_PIXELS),W=i.getParameter(i.UNPACK_SKIP_ROWS);i.pixelStorei(i.UNPACK_ROW_LENGTH,M.width);for(let $=0,oe=U.length;$<oe;$++){const xe=U[$],be=Math.floor(xe.start/4),me=Math.ceil(xe.count/4),Le=be%M.width,G=Math.floor(be/M.width),Ee=me,ge=1;i.pixelStorei(i.UNPACK_SKIP_PIXELS,Le),i.pixelStorei(i.UNPACK_SKIP_ROWS,G),t.texSubImage2D(i.TEXTURE_2D,0,Le,G,Ee,ge,Y,D,M.data)}L.clearUpdateRanges(),i.pixelStorei(i.UNPACK_ROW_LENGTH,ce),i.pixelStorei(i.UNPACK_SKIP_PIXELS,pe),i.pixelStorei(i.UNPACK_SKIP_ROWS,W)}}function fe(L,M,Y){let D=i.TEXTURE_2D;(M.isDataArrayTexture||M.isCompressedArrayTexture)&&(D=i.TEXTURE_2D_ARRAY),M.isData3DTexture&&(D=i.TEXTURE_3D);const H=se(L,M),U=M.source;t.bindTexture(D,L.__webglTexture,i.TEXTURE0+Y);const re=n.get(U);if(U.version!==re.__version||H===!0){t.activeTexture(i.TEXTURE0+Y);const ce=tt.getPrimaries(tt.workingColorSpace),pe=M.colorSpace===$n?null:tt.getPrimaries(M.colorSpace),W=M.colorSpace===$n||ce===pe?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,M.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,M.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,M.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,W);let $=_(M.image,!1,s.maxTextureSize);$=ae(M,$);const oe=r.convert(M.format,M.colorSpace),xe=r.convert(M.type);let be=S(M.internalFormat,oe,xe,M.colorSpace,M.isVideoTexture);ee(D,M);let me;const Le=M.mipmaps,G=M.isVideoTexture!==!0,Ee=re.__version===void 0||H===!0,ge=U.dataReady,de=A(M,$);if(M.isDepthTexture)be=y(M.format===zs,M.type),Ee&&(G?t.texStorage2D(i.TEXTURE_2D,1,be,$.width,$.height):t.texImage2D(i.TEXTURE_2D,0,be,$.width,$.height,0,oe,xe,null));else if(M.isDataTexture)if(Le.length>0){G&&Ee&&t.texStorage2D(i.TEXTURE_2D,de,be,Le[0].width,Le[0].height);for(let he=0,ue=Le.length;he<ue;he++)me=Le[he],G?ge&&t.texSubImage2D(i.TEXTURE_2D,he,0,0,me.width,me.height,oe,xe,me.data):t.texImage2D(i.TEXTURE_2D,he,be,me.width,me.height,0,oe,xe,me.data);M.generateMipmaps=!1}else G?(Ee&&t.texStorage2D(i.TEXTURE_2D,de,be,$.width,$.height),ge&&te(M,$,oe,xe)):t.texImage2D(i.TEXTURE_2D,0,be,$.width,$.height,0,oe,xe,$.data);else if(M.isCompressedTexture)if(M.isCompressedArrayTexture){G&&Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,de,be,Le[0].width,Le[0].height,$.depth);for(let he=0,ue=Le.length;he<ue;he++)if(me=Le[he],M.format!==hn)if(oe!==null)if(G){if(ge)if(M.layerUpdates.size>0){const we=ru(me.width,me.height,M.format,M.type);for(const Ue of M.layerUpdates){const at=me.data.subarray(Ue*we/me.data.BYTES_PER_ELEMENT,(Ue+1)*we/me.data.BYTES_PER_ELEMENT);t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,he,0,0,Ue,me.width,me.height,1,oe,at)}M.clearLayerUpdates()}else t.compressedTexSubImage3D(i.TEXTURE_2D_ARRAY,he,0,0,0,me.width,me.height,$.depth,oe,me.data)}else t.compressedTexImage3D(i.TEXTURE_2D_ARRAY,he,be,me.width,me.height,$.depth,0,me.data,0,0);else console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()");else G?ge&&t.texSubImage3D(i.TEXTURE_2D_ARRAY,he,0,0,0,me.width,me.height,$.depth,oe,xe,me.data):t.texImage3D(i.TEXTURE_2D_ARRAY,he,be,me.width,me.height,$.depth,0,oe,xe,me.data)}else{G&&Ee&&t.texStorage2D(i.TEXTURE_2D,de,be,Le[0].width,Le[0].height);for(let he=0,ue=Le.length;he<ue;he++)me=Le[he],M.format!==hn?oe!==null?G?ge&&t.compressedTexSubImage2D(i.TEXTURE_2D,he,0,0,me.width,me.height,oe,me.data):t.compressedTexImage2D(i.TEXTURE_2D,he,be,me.width,me.height,0,me.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .uploadTexture()"):G?ge&&t.texSubImage2D(i.TEXTURE_2D,he,0,0,me.width,me.height,oe,xe,me.data):t.texImage2D(i.TEXTURE_2D,he,be,me.width,me.height,0,oe,xe,me.data)}else if(M.isDataArrayTexture)if(G){if(Ee&&t.texStorage3D(i.TEXTURE_2D_ARRAY,de,be,$.width,$.height,$.depth),ge)if(M.layerUpdates.size>0){const he=ru($.width,$.height,M.format,M.type);for(const ue of M.layerUpdates){const we=$.data.subarray(ue*he/$.data.BYTES_PER_ELEMENT,(ue+1)*he/$.data.BYTES_PER_ELEMENT);t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,ue,$.width,$.height,1,oe,xe,we)}M.clearLayerUpdates()}else t.texSubImage3D(i.TEXTURE_2D_ARRAY,0,0,0,0,$.width,$.height,$.depth,oe,xe,$.data)}else t.texImage3D(i.TEXTURE_2D_ARRAY,0,be,$.width,$.height,$.depth,0,oe,xe,$.data);else if(M.isData3DTexture)G?(Ee&&t.texStorage3D(i.TEXTURE_3D,de,be,$.width,$.height,$.depth),ge&&t.texSubImage3D(i.TEXTURE_3D,0,0,0,0,$.width,$.height,$.depth,oe,xe,$.data)):t.texImage3D(i.TEXTURE_3D,0,be,$.width,$.height,$.depth,0,oe,xe,$.data);else if(M.isFramebufferTexture){if(Ee)if(G)t.texStorage2D(i.TEXTURE_2D,de,be,$.width,$.height);else{let he=$.width,ue=$.height;for(let we=0;we<de;we++)t.texImage2D(i.TEXTURE_2D,we,be,he,ue,0,oe,xe,null),he>>=1,ue>>=1}}else if(Le.length>0){if(G&&Ee){const he=ve(Le[0]);t.texStorage2D(i.TEXTURE_2D,de,be,he.width,he.height)}for(let he=0,ue=Le.length;he<ue;he++)me=Le[he],G?ge&&t.texSubImage2D(i.TEXTURE_2D,he,0,0,oe,xe,me):t.texImage2D(i.TEXTURE_2D,he,be,oe,xe,me);M.generateMipmaps=!1}else if(G){if(Ee){const he=ve($);t.texStorage2D(i.TEXTURE_2D,de,be,he.width,he.height)}ge&&t.texSubImage2D(i.TEXTURE_2D,0,0,0,oe,xe,$)}else t.texImage2D(i.TEXTURE_2D,0,be,oe,xe,$);m(M)&&p(D),re.__version=U.version,M.onUpdate&&M.onUpdate(M)}L.__version=M.version}function le(L,M,Y){if(M.image.length!==6)return;const D=se(L,M),H=M.source;t.bindTexture(i.TEXTURE_CUBE_MAP,L.__webglTexture,i.TEXTURE0+Y);const U=n.get(H);if(H.version!==U.__version||D===!0){t.activeTexture(i.TEXTURE0+Y);const re=tt.getPrimaries(tt.workingColorSpace),ce=M.colorSpace===$n?null:tt.getPrimaries(M.colorSpace),pe=M.colorSpace===$n||re===ce?i.NONE:i.BROWSER_DEFAULT_WEBGL;i.pixelStorei(i.UNPACK_FLIP_Y_WEBGL,M.flipY),i.pixelStorei(i.UNPACK_PREMULTIPLY_ALPHA_WEBGL,M.premultiplyAlpha),i.pixelStorei(i.UNPACK_ALIGNMENT,M.unpackAlignment),i.pixelStorei(i.UNPACK_COLORSPACE_CONVERSION_WEBGL,pe);const W=M.isCompressedTexture||M.image[0].isCompressedTexture,$=M.image[0]&&M.image[0].isDataTexture,oe=[];for(let ue=0;ue<6;ue++)!W&&!$?oe[ue]=_(M.image[ue],!0,s.maxCubemapSize):oe[ue]=$?M.image[ue].image:M.image[ue],oe[ue]=ae(M,oe[ue]);const xe=oe[0],be=r.convert(M.format,M.colorSpace),me=r.convert(M.type),Le=S(M.internalFormat,be,me,M.colorSpace),G=M.isVideoTexture!==!0,Ee=U.__version===void 0||D===!0,ge=H.dataReady;let de=A(M,xe);ee(i.TEXTURE_CUBE_MAP,M);let he;if(W){G&&Ee&&t.texStorage2D(i.TEXTURE_CUBE_MAP,de,Le,xe.width,xe.height);for(let ue=0;ue<6;ue++){he=oe[ue].mipmaps;for(let we=0;we<he.length;we++){const Ue=he[we];M.format!==hn?be!==null?G?ge&&t.compressedTexSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we,0,0,Ue.width,Ue.height,be,Ue.data):t.compressedTexImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we,Le,Ue.width,Ue.height,0,Ue.data):console.warn("THREE.WebGLRenderer: Attempt to load unsupported compressed texture format in .setTextureCube()"):G?ge&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we,0,0,Ue.width,Ue.height,be,me,Ue.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we,Le,Ue.width,Ue.height,0,be,me,Ue.data)}}}else{if(he=M.mipmaps,G&&Ee){he.length>0&&de++;const ue=ve(oe[0]);t.texStorage2D(i.TEXTURE_CUBE_MAP,de,Le,ue.width,ue.height)}for(let ue=0;ue<6;ue++)if($){G?ge&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,0,0,0,oe[ue].width,oe[ue].height,be,me,oe[ue].data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,0,Le,oe[ue].width,oe[ue].height,0,be,me,oe[ue].data);for(let we=0;we<he.length;we++){const at=he[we].image[ue].image;G?ge&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we+1,0,0,at.width,at.height,be,me,at.data):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we+1,Le,at.width,at.height,0,be,me,at.data)}}else{G?ge&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,0,0,0,be,me,oe[ue]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,0,Le,be,me,oe[ue]);for(let we=0;we<he.length;we++){const Ue=he[we];G?ge&&t.texSubImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we+1,0,0,be,me,Ue.image[ue]):t.texImage2D(i.TEXTURE_CUBE_MAP_POSITIVE_X+ue,we+1,Le,be,me,Ue.image[ue])}}}m(M)&&p(i.TEXTURE_CUBE_MAP),U.__version=H.version,M.onUpdate&&M.onUpdate(M)}L.__version=M.version}function _e(L,M,Y,D,H,U){const re=r.convert(Y.format,Y.colorSpace),ce=r.convert(Y.type),pe=S(Y.internalFormat,re,ce,Y.colorSpace),W=n.get(M),$=n.get(Y);if($.__renderTarget=M,!W.__hasExternalTextures){const oe=Math.max(1,M.width>>U),xe=Math.max(1,M.height>>U);H===i.TEXTURE_3D||H===i.TEXTURE_2D_ARRAY?t.texImage3D(H,U,pe,oe,xe,M.depth,0,re,ce,null):t.texImage2D(H,U,pe,oe,xe,0,re,ce,null)}t.bindFramebuffer(i.FRAMEBUFFER,L),qe(M)?a.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,D,H,$.__webglTexture,0,Ce(M)):(H===i.TEXTURE_2D||H>=i.TEXTURE_CUBE_MAP_POSITIVE_X&&H<=i.TEXTURE_CUBE_MAP_NEGATIVE_Z)&&i.framebufferTexture2D(i.FRAMEBUFFER,D,H,$.__webglTexture,U),t.bindFramebuffer(i.FRAMEBUFFER,null)}function Te(L,M,Y){if(i.bindRenderbuffer(i.RENDERBUFFER,L),M.depthBuffer){const D=M.depthTexture,H=D&&D.isDepthTexture?D.type:null,U=y(M.stencilBuffer,H),re=M.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,ce=Ce(M);qe(M)?a.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,ce,U,M.width,M.height):Y?i.renderbufferStorageMultisample(i.RENDERBUFFER,ce,U,M.width,M.height):i.renderbufferStorage(i.RENDERBUFFER,U,M.width,M.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,re,i.RENDERBUFFER,L)}else{const D=M.textures;for(let H=0;H<D.length;H++){const U=D[H],re=r.convert(U.format,U.colorSpace),ce=r.convert(U.type),pe=S(U.internalFormat,re,ce,U.colorSpace),W=Ce(M);Y&&qe(M)===!1?i.renderbufferStorageMultisample(i.RENDERBUFFER,W,pe,M.width,M.height):qe(M)?a.renderbufferStorageMultisampleEXT(i.RENDERBUFFER,W,pe,M.width,M.height):i.renderbufferStorage(i.RENDERBUFFER,pe,M.width,M.height)}}i.bindRenderbuffer(i.RENDERBUFFER,null)}function Se(L,M){if(M&&M.isWebGLCubeRenderTarget)throw new Error("Depth Texture with cube render targets is not supported");if(t.bindFramebuffer(i.FRAMEBUFFER,L),!(M.depthTexture&&M.depthTexture.isDepthTexture))throw new Error("renderTarget.depthTexture must be an instance of THREE.DepthTexture");const D=n.get(M.depthTexture);D.__renderTarget=M,(!D.__webglTexture||M.depthTexture.image.width!==M.width||M.depthTexture.image.height!==M.height)&&(M.depthTexture.image.width=M.width,M.depthTexture.image.height=M.height,M.depthTexture.needsUpdate=!0),K(M.depthTexture,0);const H=D.__webglTexture,U=Ce(M);if(M.depthTexture.format===ks)qe(M)?a.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,H,0,U):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_ATTACHMENT,i.TEXTURE_2D,H,0);else if(M.depthTexture.format===zs)qe(M)?a.framebufferTexture2DMultisampleEXT(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,H,0,U):i.framebufferTexture2D(i.FRAMEBUFFER,i.DEPTH_STENCIL_ATTACHMENT,i.TEXTURE_2D,H,0);else throw new Error("Unknown depthTexture format")}function Ie(L){const M=n.get(L),Y=L.isWebGLCubeRenderTarget===!0;if(M.__boundDepthTexture!==L.depthTexture){const D=L.depthTexture;if(M.__depthDisposeCallback&&M.__depthDisposeCallback(),D){const H=()=>{delete M.__boundDepthTexture,delete M.__depthDisposeCallback,D.removeEventListener("dispose",H)};D.addEventListener("dispose",H),M.__depthDisposeCallback=H}M.__boundDepthTexture=D}if(L.depthTexture&&!M.__autoAllocateDepthBuffer){if(Y)throw new Error("target.depthTexture not supported in Cube render targets");const D=L.texture.mipmaps;D&&D.length>0?Se(M.__webglFramebuffer[0],L):Se(M.__webglFramebuffer,L)}else if(Y){M.__webglDepthbuffer=[];for(let D=0;D<6;D++)if(t.bindFramebuffer(i.FRAMEBUFFER,M.__webglFramebuffer[D]),M.__webglDepthbuffer[D]===void 0)M.__webglDepthbuffer[D]=i.createRenderbuffer(),Te(M.__webglDepthbuffer[D],L,!1);else{const H=L.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,U=M.__webglDepthbuffer[D];i.bindRenderbuffer(i.RENDERBUFFER,U),i.framebufferRenderbuffer(i.FRAMEBUFFER,H,i.RENDERBUFFER,U)}}else{const D=L.texture.mipmaps;if(D&&D.length>0?t.bindFramebuffer(i.FRAMEBUFFER,M.__webglFramebuffer[0]):t.bindFramebuffer(i.FRAMEBUFFER,M.__webglFramebuffer),M.__webglDepthbuffer===void 0)M.__webglDepthbuffer=i.createRenderbuffer(),Te(M.__webglDepthbuffer,L,!1);else{const H=L.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,U=M.__webglDepthbuffer;i.bindRenderbuffer(i.RENDERBUFFER,U),i.framebufferRenderbuffer(i.FRAMEBUFFER,H,i.RENDERBUFFER,U)}}t.bindFramebuffer(i.FRAMEBUFFER,null)}function je(L,M,Y){const D=n.get(L);M!==void 0&&_e(D.__webglFramebuffer,L,L.texture,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,0),Y!==void 0&&Ie(L)}function ze(L){const M=L.texture,Y=n.get(L),D=n.get(M);L.addEventListener("dispose",C);const H=L.textures,U=L.isWebGLCubeRenderTarget===!0,re=H.length>1;if(re||(D.__webglTexture===void 0&&(D.__webglTexture=i.createTexture()),D.__version=M.version,o.memory.textures++),U){Y.__webglFramebuffer=[];for(let ce=0;ce<6;ce++)if(M.mipmaps&&M.mipmaps.length>0){Y.__webglFramebuffer[ce]=[];for(let pe=0;pe<M.mipmaps.length;pe++)Y.__webglFramebuffer[ce][pe]=i.createFramebuffer()}else Y.__webglFramebuffer[ce]=i.createFramebuffer()}else{if(M.mipmaps&&M.mipmaps.length>0){Y.__webglFramebuffer=[];for(let ce=0;ce<M.mipmaps.length;ce++)Y.__webglFramebuffer[ce]=i.createFramebuffer()}else Y.__webglFramebuffer=i.createFramebuffer();if(re)for(let ce=0,pe=H.length;ce<pe;ce++){const W=n.get(H[ce]);W.__webglTexture===void 0&&(W.__webglTexture=i.createTexture(),o.memory.textures++)}if(L.samples>0&&qe(L)===!1){Y.__webglMultisampledFramebuffer=i.createFramebuffer(),Y.__webglColorRenderbuffer=[],t.bindFramebuffer(i.FRAMEBUFFER,Y.__webglMultisampledFramebuffer);for(let ce=0;ce<H.length;ce++){const pe=H[ce];Y.__webglColorRenderbuffer[ce]=i.createRenderbuffer(),i.bindRenderbuffer(i.RENDERBUFFER,Y.__webglColorRenderbuffer[ce]);const W=r.convert(pe.format,pe.colorSpace),$=r.convert(pe.type),oe=S(pe.internalFormat,W,$,pe.colorSpace,L.isXRRenderTarget===!0),xe=Ce(L);i.renderbufferStorageMultisample(i.RENDERBUFFER,xe,oe,L.width,L.height),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+ce,i.RENDERBUFFER,Y.__webglColorRenderbuffer[ce])}i.bindRenderbuffer(i.RENDERBUFFER,null),L.depthBuffer&&(Y.__webglDepthRenderbuffer=i.createRenderbuffer(),Te(Y.__webglDepthRenderbuffer,L,!0)),t.bindFramebuffer(i.FRAMEBUFFER,null)}}if(U){t.bindTexture(i.TEXTURE_CUBE_MAP,D.__webglTexture),ee(i.TEXTURE_CUBE_MAP,M);for(let ce=0;ce<6;ce++)if(M.mipmaps&&M.mipmaps.length>0)for(let pe=0;pe<M.mipmaps.length;pe++)_e(Y.__webglFramebuffer[ce][pe],L,M,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+ce,pe);else _e(Y.__webglFramebuffer[ce],L,M,i.COLOR_ATTACHMENT0,i.TEXTURE_CUBE_MAP_POSITIVE_X+ce,0);m(M)&&p(i.TEXTURE_CUBE_MAP),t.unbindTexture()}else if(re){for(let ce=0,pe=H.length;ce<pe;ce++){const W=H[ce],$=n.get(W);t.bindTexture(i.TEXTURE_2D,$.__webglTexture),ee(i.TEXTURE_2D,W),_e(Y.__webglFramebuffer,L,W,i.COLOR_ATTACHMENT0+ce,i.TEXTURE_2D,0),m(W)&&p(i.TEXTURE_2D)}t.unbindTexture()}else{let ce=i.TEXTURE_2D;if((L.isWebGL3DRenderTarget||L.isWebGLArrayRenderTarget)&&(ce=L.isWebGL3DRenderTarget?i.TEXTURE_3D:i.TEXTURE_2D_ARRAY),t.bindTexture(ce,D.__webglTexture),ee(ce,M),M.mipmaps&&M.mipmaps.length>0)for(let pe=0;pe<M.mipmaps.length;pe++)_e(Y.__webglFramebuffer[pe],L,M,i.COLOR_ATTACHMENT0,ce,pe);else _e(Y.__webglFramebuffer,L,M,i.COLOR_ATTACHMENT0,ce,0);m(M)&&p(ce),t.unbindTexture()}L.depthBuffer&&Ie(L)}function O(L){const M=L.textures;for(let Y=0,D=M.length;Y<D;Y++){const H=M[Y];if(m(H)){const U=E(L),re=n.get(H).__webglTexture;t.bindTexture(U,re),p(U),t.unbindTexture()}}}const ut=[],He=[];function Xe(L){if(L.samples>0){if(qe(L)===!1){const M=L.textures,Y=L.width,D=L.height;let H=i.COLOR_BUFFER_BIT;const U=L.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT,re=n.get(L),ce=M.length>1;if(ce)for(let W=0;W<M.length;W++)t.bindFramebuffer(i.FRAMEBUFFER,re.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+W,i.RENDERBUFFER,null),t.bindFramebuffer(i.FRAMEBUFFER,re.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+W,i.TEXTURE_2D,null,0);t.bindFramebuffer(i.READ_FRAMEBUFFER,re.__webglMultisampledFramebuffer);const pe=L.texture.mipmaps;pe&&pe.length>0?t.bindFramebuffer(i.DRAW_FRAMEBUFFER,re.__webglFramebuffer[0]):t.bindFramebuffer(i.DRAW_FRAMEBUFFER,re.__webglFramebuffer);for(let W=0;W<M.length;W++){if(L.resolveDepthBuffer&&(L.depthBuffer&&(H|=i.DEPTH_BUFFER_BIT),L.stencilBuffer&&L.resolveStencilBuffer&&(H|=i.STENCIL_BUFFER_BIT)),ce){i.framebufferRenderbuffer(i.READ_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.RENDERBUFFER,re.__webglColorRenderbuffer[W]);const $=n.get(M[W]).__webglTexture;i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0,i.TEXTURE_2D,$,0)}i.blitFramebuffer(0,0,Y,D,0,0,Y,D,H,i.NEAREST),c===!0&&(ut.length=0,He.length=0,ut.push(i.COLOR_ATTACHMENT0+W),L.depthBuffer&&L.resolveDepthBuffer===!1&&(ut.push(U),He.push(U),i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,He)),i.invalidateFramebuffer(i.READ_FRAMEBUFFER,ut))}if(t.bindFramebuffer(i.READ_FRAMEBUFFER,null),t.bindFramebuffer(i.DRAW_FRAMEBUFFER,null),ce)for(let W=0;W<M.length;W++){t.bindFramebuffer(i.FRAMEBUFFER,re.__webglMultisampledFramebuffer),i.framebufferRenderbuffer(i.FRAMEBUFFER,i.COLOR_ATTACHMENT0+W,i.RENDERBUFFER,re.__webglColorRenderbuffer[W]);const $=n.get(M[W]).__webglTexture;t.bindFramebuffer(i.FRAMEBUFFER,re.__webglFramebuffer),i.framebufferTexture2D(i.DRAW_FRAMEBUFFER,i.COLOR_ATTACHMENT0+W,i.TEXTURE_2D,$,0)}t.bindFramebuffer(i.DRAW_FRAMEBUFFER,re.__webglMultisampledFramebuffer)}else if(L.depthBuffer&&L.resolveDepthBuffer===!1&&c){const M=L.stencilBuffer?i.DEPTH_STENCIL_ATTACHMENT:i.DEPTH_ATTACHMENT;i.invalidateFramebuffer(i.DRAW_FRAMEBUFFER,[M])}}}function Ce(L){return Math.min(s.maxSamples,L.samples)}function qe(L){const M=n.get(L);return L.samples>0&&e.has("WEBGL_multisampled_render_to_texture")===!0&&M.__useRenderToTexture!==!1}function q(L){const M=o.render.frame;d.get(L)!==M&&(d.set(L,M),L.update())}function ae(L,M){const Y=L.colorSpace,D=L.format,H=L.type;return L.isCompressedTexture===!0||L.isVideoTexture===!0||Y!==os&&Y!==$n&&(tt.getTransfer(Y)===ct?(D!==hn||H!==xn)&&console.warn("THREE.WebGLTextures: sRGB encoded textures have to use RGBAFormat and UnsignedByteType."):console.error("THREE.WebGLTextures: Unsupported texture color space:",Y)),M}function ve(L){return typeof HTMLImageElement<"u"&&L instanceof HTMLImageElement?(l.width=L.naturalWidth||L.width,l.height=L.naturalHeight||L.height):typeof VideoFrame<"u"&&L instanceof VideoFrame?(l.width=L.displayWidth,l.height=L.displayHeight):(l.width=L.width,l.height=L.height),l}this.allocateTextureUnit=N,this.resetTextureUnits=P,this.setTexture2D=K,this.setTexture2DArray=Q,this.setTexture3D=J,this.setTextureCube=z,this.rebindTextures=je,this.setupRenderTarget=ze,this.updateRenderTargetMipmap=O,this.updateMultisampleRenderTarget=Xe,this.setupDepthRenderbuffer=Ie,this.setupFrameBufferTexture=_e,this.useMultisampledRTT=qe}function lx(i,e){function t(n,s=$n){let r;const o=tt.getTransfer(s);if(n===xn)return i.UNSIGNED_BYTE;if(n===Rc)return i.UNSIGNED_SHORT_4_4_4_4;if(n===wc)return i.UNSIGNED_SHORT_5_5_5_1;if(n===Uh)return i.UNSIGNED_INT_5_9_9_9_REV;if(n===Dh)return i.BYTE;if(n===Nh)return i.SHORT;if(n===Os)return i.UNSIGNED_SHORT;if(n===Cc)return i.INT;if(n===bi)return i.UNSIGNED_INT;if(n===_n)return i.FLOAT;if(n===Ws)return i.HALF_FLOAT;if(n===Fh)return i.ALPHA;if(n===Oh)return i.RGB;if(n===hn)return i.RGBA;if(n===ks)return i.DEPTH_COMPONENT;if(n===zs)return i.DEPTH_STENCIL;if(n===Pc)return i.RED;if(n===Lc)return i.RED_INTEGER;if(n===Bh)return i.RG;if(n===Ic)return i.RG_INTEGER;if(n===Dc)return i.RGBA_INTEGER;if(n===Nr||n===Ur||n===Fr||n===Or)if(o===ct)if(r=e.get("WEBGL_compressed_texture_s3tc_srgb"),r!==null){if(n===Nr)return r.COMPRESSED_SRGB_S3TC_DXT1_EXT;if(n===Ur)return r.COMPRESSED_SRGB_ALPHA_S3TC_DXT1_EXT;if(n===Fr)return r.COMPRESSED_SRGB_ALPHA_S3TC_DXT3_EXT;if(n===Or)return r.COMPRESSED_SRGB_ALPHA_S3TC_DXT5_EXT}else return null;else if(r=e.get("WEBGL_compressed_texture_s3tc"),r!==null){if(n===Nr)return r.COMPRESSED_RGB_S3TC_DXT1_EXT;if(n===Ur)return r.COMPRESSED_RGBA_S3TC_DXT1_EXT;if(n===Fr)return r.COMPRESSED_RGBA_S3TC_DXT3_EXT;if(n===Or)return r.COMPRESSED_RGBA_S3TC_DXT5_EXT}else return null;if(n===Ha||n===Ga||n===Va||n===Wa)if(r=e.get("WEBGL_compressed_texture_pvrtc"),r!==null){if(n===Ha)return r.COMPRESSED_RGB_PVRTC_4BPPV1_IMG;if(n===Ga)return r.COMPRESSED_RGB_PVRTC_2BPPV1_IMG;if(n===Va)return r.COMPRESSED_RGBA_PVRTC_4BPPV1_IMG;if(n===Wa)return r.COMPRESSED_RGBA_PVRTC_2BPPV1_IMG}else return null;if(n===Xa||n===qa||n===Ya)if(r=e.get("WEBGL_compressed_texture_etc"),r!==null){if(n===Xa||n===qa)return o===ct?r.COMPRESSED_SRGB8_ETC2:r.COMPRESSED_RGB8_ETC2;if(n===Ya)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ETC2_EAC:r.COMPRESSED_RGBA8_ETC2_EAC}else return null;if(n===$a||n===ja||n===Za||n===Ka||n===Ja||n===Qa||n===ec||n===tc||n===nc||n===ic||n===sc||n===rc||n===oc||n===ac)if(r=e.get("WEBGL_compressed_texture_astc"),r!==null){if(n===$a)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_4x4_KHR:r.COMPRESSED_RGBA_ASTC_4x4_KHR;if(n===ja)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_5x4_KHR:r.COMPRESSED_RGBA_ASTC_5x4_KHR;if(n===Za)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_5x5_KHR:r.COMPRESSED_RGBA_ASTC_5x5_KHR;if(n===Ka)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_6x5_KHR:r.COMPRESSED_RGBA_ASTC_6x5_KHR;if(n===Ja)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_6x6_KHR:r.COMPRESSED_RGBA_ASTC_6x6_KHR;if(n===Qa)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_8x5_KHR:r.COMPRESSED_RGBA_ASTC_8x5_KHR;if(n===ec)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_8x6_KHR:r.COMPRESSED_RGBA_ASTC_8x6_KHR;if(n===tc)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_8x8_KHR:r.COMPRESSED_RGBA_ASTC_8x8_KHR;if(n===nc)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_10x5_KHR:r.COMPRESSED_RGBA_ASTC_10x5_KHR;if(n===ic)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_10x6_KHR:r.COMPRESSED_RGBA_ASTC_10x6_KHR;if(n===sc)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_10x8_KHR:r.COMPRESSED_RGBA_ASTC_10x8_KHR;if(n===rc)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_10x10_KHR:r.COMPRESSED_RGBA_ASTC_10x10_KHR;if(n===oc)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_12x10_KHR:r.COMPRESSED_RGBA_ASTC_12x10_KHR;if(n===ac)return o===ct?r.COMPRESSED_SRGB8_ALPHA8_ASTC_12x12_KHR:r.COMPRESSED_RGBA_ASTC_12x12_KHR}else return null;if(n===Br||n===cc||n===lc)if(r=e.get("EXT_texture_compression_bptc"),r!==null){if(n===Br)return o===ct?r.COMPRESSED_SRGB_ALPHA_BPTC_UNORM_EXT:r.COMPRESSED_RGBA_BPTC_UNORM_EXT;if(n===cc)return r.COMPRESSED_RGB_BPTC_SIGNED_FLOAT_EXT;if(n===lc)return r.COMPRESSED_RGB_BPTC_UNSIGNED_FLOAT_EXT}else return null;if(n===kh||n===uc||n===hc||n===dc)if(r=e.get("EXT_texture_compression_rgtc"),r!==null){if(n===Br)return r.COMPRESSED_RED_RGTC1_EXT;if(n===uc)return r.COMPRESSED_SIGNED_RED_RGTC1_EXT;if(n===hc)return r.COMPRESSED_RED_GREEN_RGTC2_EXT;if(n===dc)return r.COMPRESSED_SIGNED_RED_GREEN_RGTC2_EXT}else return null;return n===Bs?i.UNSIGNED_INT_24_8:i[n]!==void 0?i[n]:null}return{convert:t}}const ux=`
void main() {

	gl_Position = vec4( position, 1.0 );

}`,hx=`
uniform sampler2DArray depthColor;
uniform float depthWidth;
uniform float depthHeight;

void main() {

	vec2 coord = vec2( gl_FragCoord.x / depthWidth, gl_FragCoord.y / depthHeight );

	if ( coord.x >= 1.0 ) {

		gl_FragDepth = texture( depthColor, vec3( coord.x - 1.0, coord.y, 1 ) ).r;

	} else {

		gl_FragDepth = texture( depthColor, vec3( coord.x, coord.y, 0 ) ).r;

	}

}`;class dx{constructor(){this.texture=null,this.mesh=null,this.depthNear=0,this.depthFar=0}init(e,t,n){if(this.texture===null){const s=new Dt,r=e.properties.get(s);r.__webglTexture=t.texture,(t.depthNear!==n.depthNear||t.depthFar!==n.depthFar)&&(this.depthNear=t.depthNear,this.depthFar=t.depthFar),this.texture=s}}getMesh(e){if(this.texture!==null&&this.mesh===null){const t=e.cameras[0].viewport,n=new Mn({vertexShader:ux,fragmentShader:hx,uniforms:{depthColor:{value:this.texture},depthWidth:{value:t.z},depthHeight:{value:t.w}}});this.mesh=new Et(new ls(20,20),n)}return this.mesh}reset(){this.texture=null,this.mesh=null}getDepthTexture(){return this.texture}}class fx extends us{constructor(e,t){super();const n=this;let s=null,r=1,o=null,a="local-floor",c=1,l=null,d=null,u=null,h=null,f=null,g=null;const _=new dx,m=t.getContextAttributes();let p=null,E=null;const S=[],y=[],A=new Ge;let T=null;const C=new Qt;C.viewport=new lt;const I=new Qt;I.viewport=new lt;const x=[C,I],v=new Ig;let b=null,P=null;this.cameraAutoUpdate=!0,this.enabled=!1,this.isPresenting=!1,this.getController=function(X){let te=S[X];return te===void 0&&(te=new qo,S[X]=te),te.getTargetRaySpace()},this.getControllerGrip=function(X){let te=S[X];return te===void 0&&(te=new qo,S[X]=te),te.getGripSpace()},this.getHand=function(X){let te=S[X];return te===void 0&&(te=new qo,S[X]=te),te.getHandSpace()};function N(X){const te=y.indexOf(X.inputSource);if(te===-1)return;const fe=S[te];fe!==void 0&&(fe.update(X.inputSource,X.frame,l||o),fe.dispatchEvent({type:X.type,data:X.inputSource}))}function k(){s.removeEventListener("select",N),s.removeEventListener("selectstart",N),s.removeEventListener("selectend",N),s.removeEventListener("squeeze",N),s.removeEventListener("squeezestart",N),s.removeEventListener("squeezeend",N),s.removeEventListener("end",k),s.removeEventListener("inputsourceschange",K);for(let X=0;X<S.length;X++){const te=y[X];te!==null&&(y[X]=null,S[X].disconnect(te))}b=null,P=null,_.reset(),e.setRenderTarget(p),f=null,h=null,u=null,s=null,E=null,se.stop(),n.isPresenting=!1,e.setPixelRatio(T),e.setSize(A.width,A.height,!1),n.dispatchEvent({type:"sessionend"})}this.setFramebufferScaleFactor=function(X){r=X,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change framebuffer scale while presenting.")},this.setReferenceSpaceType=function(X){a=X,n.isPresenting===!0&&console.warn("THREE.WebXRManager: Cannot change reference space type while presenting.")},this.getReferenceSpace=function(){return l||o},this.setReferenceSpace=function(X){l=X},this.getBaseLayer=function(){return h!==null?h:f},this.getBinding=function(){return u},this.getFrame=function(){return g},this.getSession=function(){return s},this.setSession=async function(X){if(s=X,s!==null){if(p=e.getRenderTarget(),s.addEventListener("select",N),s.addEventListener("selectstart",N),s.addEventListener("selectend",N),s.addEventListener("squeeze",N),s.addEventListener("squeezestart",N),s.addEventListener("squeezeend",N),s.addEventListener("end",k),s.addEventListener("inputsourceschange",K),m.xrCompatible!==!0&&await t.makeXRCompatible(),T=e.getPixelRatio(),e.getSize(A),typeof XRWebGLBinding<"u"&&"createProjectionLayer"in XRWebGLBinding.prototype){let fe=null,le=null,_e=null;m.depth&&(_e=m.stencil?t.DEPTH24_STENCIL8:t.DEPTH_COMPONENT24,fe=m.stencil?zs:ks,le=m.stencil?Bs:bi);const Te={colorFormat:t.RGBA8,depthFormat:_e,scaleFactor:r};u=new XRWebGLBinding(s,t),h=u.createProjectionLayer(Te),s.updateRenderState({layers:[h]}),e.setPixelRatio(1),e.setSize(h.textureWidth,h.textureHeight,!1),E=new Ei(h.textureWidth,h.textureHeight,{format:hn,type:xn,depthTexture:new td(h.textureWidth,h.textureHeight,le,void 0,void 0,void 0,void 0,void 0,void 0,fe),stencilBuffer:m.stencil,colorSpace:e.outputColorSpace,samples:m.antialias?4:0,resolveDepthBuffer:h.ignoreDepthValues===!1,resolveStencilBuffer:h.ignoreDepthValues===!1})}else{const fe={antialias:m.antialias,alpha:!0,depth:m.depth,stencil:m.stencil,framebufferScaleFactor:r};f=new XRWebGLLayer(s,t,fe),s.updateRenderState({baseLayer:f}),e.setPixelRatio(1),e.setSize(f.framebufferWidth,f.framebufferHeight,!1),E=new Ei(f.framebufferWidth,f.framebufferHeight,{format:hn,type:xn,colorSpace:e.outputColorSpace,stencilBuffer:m.stencil,resolveDepthBuffer:f.ignoreDepthValues===!1,resolveStencilBuffer:f.ignoreDepthValues===!1})}E.isXRRenderTarget=!0,this.setFoveation(c),l=null,o=await s.requestReferenceSpace(a),se.setContext(s),se.start(),n.isPresenting=!0,n.dispatchEvent({type:"sessionstart"})}},this.getEnvironmentBlendMode=function(){if(s!==null)return s.environmentBlendMode},this.getDepthTexture=function(){return _.getDepthTexture()};function K(X){for(let te=0;te<X.removed.length;te++){const fe=X.removed[te],le=y.indexOf(fe);le>=0&&(y[le]=null,S[le].disconnect(fe))}for(let te=0;te<X.added.length;te++){const fe=X.added[te];let le=y.indexOf(fe);if(le===-1){for(let Te=0;Te<S.length;Te++)if(Te>=y.length){y.push(fe),le=Te;break}else if(y[Te]===null){y[Te]=fe,le=Te;break}if(le===-1)break}const _e=S[le];_e&&_e.connect(fe)}}const Q=new B,J=new B;function z(X,te,fe){Q.setFromMatrixPosition(te.matrixWorld),J.setFromMatrixPosition(fe.matrixWorld);const le=Q.distanceTo(J),_e=te.projectionMatrix.elements,Te=fe.projectionMatrix.elements,Se=_e[14]/(_e[10]-1),Ie=_e[14]/(_e[10]+1),je=(_e[9]+1)/_e[5],ze=(_e[9]-1)/_e[5],O=(_e[8]-1)/_e[0],ut=(Te[8]+1)/Te[0],He=Se*O,Xe=Se*ut,Ce=le/(-O+ut),qe=Ce*-O;if(te.matrixWorld.decompose(X.position,X.quaternion,X.scale),X.translateX(qe),X.translateZ(Ce),X.matrixWorld.compose(X.position,X.quaternion,X.scale),X.matrixWorldInverse.copy(X.matrixWorld).invert(),_e[10]===-1)X.projectionMatrix.copy(te.projectionMatrix),X.projectionMatrixInverse.copy(te.projectionMatrixInverse);else{const q=Se+Ce,ae=Ie+Ce,ve=He-qe,L=Xe+(le-qe),M=je*Ie/ae*q,Y=ze*Ie/ae*q;X.projectionMatrix.makePerspective(ve,L,M,Y,q,ae),X.projectionMatrixInverse.copy(X.projectionMatrix).invert()}}function F(X,te){te===null?X.matrixWorld.copy(X.matrix):X.matrixWorld.multiplyMatrices(te.matrixWorld,X.matrix),X.matrixWorldInverse.copy(X.matrixWorld).invert()}this.updateCamera=function(X){if(s===null)return;let te=X.near,fe=X.far;_.texture!==null&&(_.depthNear>0&&(te=_.depthNear),_.depthFar>0&&(fe=_.depthFar)),v.near=I.near=C.near=te,v.far=I.far=C.far=fe,(b!==v.near||P!==v.far)&&(s.updateRenderState({depthNear:v.near,depthFar:v.far}),b=v.near,P=v.far),C.layers.mask=X.layers.mask|2,I.layers.mask=X.layers.mask|4,v.layers.mask=C.layers.mask|I.layers.mask;const le=X.parent,_e=v.cameras;F(v,le);for(let Te=0;Te<_e.length;Te++)F(_e[Te],le);_e.length===2?z(v,C,I):v.projectionMatrix.copy(C.projectionMatrix),w(X,v,le)};function w(X,te,fe){fe===null?X.matrix.copy(te.matrixWorld):(X.matrix.copy(fe.matrixWorld),X.matrix.invert(),X.matrix.multiply(te.matrixWorld)),X.matrix.decompose(X.position,X.quaternion,X.scale),X.updateMatrixWorld(!0),X.projectionMatrix.copy(te.projectionMatrix),X.projectionMatrixInverse.copy(te.projectionMatrixInverse),X.isPerspectiveCamera&&(X.fov=Hs*2*Math.atan(1/X.projectionMatrix.elements[5]),X.zoom=1)}this.getCamera=function(){return v},this.getFoveation=function(){if(!(h===null&&f===null))return c},this.setFoveation=function(X){c=X,h!==null&&(h.fixedFoveation=X),f!==null&&f.fixedFoveation!==void 0&&(f.fixedFoveation=X)},this.hasDepthSensing=function(){return _.texture!==null},this.getDepthSensingMesh=function(){return _.getMesh(v)};let V=null;function ee(X,te){if(d=te.getViewerPose(l||o),g=te,d!==null){const fe=d.views;f!==null&&(e.setRenderTargetFramebuffer(E,f.framebuffer),e.setRenderTarget(E));let le=!1;fe.length!==v.cameras.length&&(v.cameras.length=0,le=!0);for(let Se=0;Se<fe.length;Se++){const Ie=fe[Se];let je=null;if(f!==null)je=f.getViewport(Ie);else{const O=u.getViewSubImage(h,Ie);je=O.viewport,Se===0&&(e.setRenderTargetTextures(E,O.colorTexture,O.depthStencilTexture),e.setRenderTarget(E))}let ze=x[Se];ze===void 0&&(ze=new Qt,ze.layers.enable(Se),ze.viewport=new lt,x[Se]=ze),ze.matrix.fromArray(Ie.transform.matrix),ze.matrix.decompose(ze.position,ze.quaternion,ze.scale),ze.projectionMatrix.fromArray(Ie.projectionMatrix),ze.projectionMatrixInverse.copy(ze.projectionMatrix).invert(),ze.viewport.set(je.x,je.y,je.width,je.height),Se===0&&(v.matrix.copy(ze.matrix),v.matrix.decompose(v.position,v.quaternion,v.scale)),le===!0&&v.cameras.push(ze)}const _e=s.enabledFeatures;if(_e&&_e.includes("depth-sensing")&&s.depthUsage=="gpu-optimized"&&u){const Se=u.getDepthInformation(fe[0]);Se&&Se.isValid&&Se.texture&&_.init(e,Se,s.renderState)}}for(let fe=0;fe<S.length;fe++){const le=y[fe],_e=S[fe];le!==null&&_e!==void 0&&_e.update(le,te,l||o)}V&&V(X,te),te.detectedPlanes&&n.dispatchEvent({type:"planesdetected",data:te}),g=null}const se=new sd;se.setAnimationLoop(ee),this.setAnimationLoop=function(X){V=X},this.dispose=function(){}}}const hi=new Sn,px=new nt;function mx(i,e){function t(m,p){m.matrixAutoUpdate===!0&&m.updateMatrix(),p.value.copy(m.matrix)}function n(m,p){p.color.getRGB(m.fogColor.value,Yh(i)),p.isFog?(m.fogNear.value=p.near,m.fogFar.value=p.far):p.isFogExp2&&(m.fogDensity.value=p.density)}function s(m,p,E,S,y){p.isMeshBasicMaterial||p.isMeshLambertMaterial?r(m,p):p.isMeshToonMaterial?(r(m,p),u(m,p)):p.isMeshPhongMaterial?(r(m,p),d(m,p)):p.isMeshStandardMaterial?(r(m,p),h(m,p),p.isMeshPhysicalMaterial&&f(m,p,y)):p.isMeshMatcapMaterial?(r(m,p),g(m,p)):p.isMeshDepthMaterial?r(m,p):p.isMeshDistanceMaterial?(r(m,p),_(m,p)):p.isMeshNormalMaterial?r(m,p):p.isLineBasicMaterial?(o(m,p),p.isLineDashedMaterial&&a(m,p)):p.isPointsMaterial?c(m,p,E,S):p.isSpriteMaterial?l(m,p):p.isShadowMaterial?(m.color.value.copy(p.color),m.opacity.value=p.opacity):p.isShaderMaterial&&(p.uniformsNeedUpdate=!1)}function r(m,p){m.opacity.value=p.opacity,p.color&&m.diffuse.value.copy(p.color),p.emissive&&m.emissive.value.copy(p.emissive).multiplyScalar(p.emissiveIntensity),p.map&&(m.map.value=p.map,t(p.map,m.mapTransform)),p.alphaMap&&(m.alphaMap.value=p.alphaMap,t(p.alphaMap,m.alphaMapTransform)),p.bumpMap&&(m.bumpMap.value=p.bumpMap,t(p.bumpMap,m.bumpMapTransform),m.bumpScale.value=p.bumpScale,p.side===Bt&&(m.bumpScale.value*=-1)),p.normalMap&&(m.normalMap.value=p.normalMap,t(p.normalMap,m.normalMapTransform),m.normalScale.value.copy(p.normalScale),p.side===Bt&&m.normalScale.value.negate()),p.displacementMap&&(m.displacementMap.value=p.displacementMap,t(p.displacementMap,m.displacementMapTransform),m.displacementScale.value=p.displacementScale,m.displacementBias.value=p.displacementBias),p.emissiveMap&&(m.emissiveMap.value=p.emissiveMap,t(p.emissiveMap,m.emissiveMapTransform)),p.specularMap&&(m.specularMap.value=p.specularMap,t(p.specularMap,m.specularMapTransform)),p.alphaTest>0&&(m.alphaTest.value=p.alphaTest);const E=e.get(p),S=E.envMap,y=E.envMapRotation;S&&(m.envMap.value=S,hi.copy(y),hi.x*=-1,hi.y*=-1,hi.z*=-1,S.isCubeTexture&&S.isRenderTargetTexture===!1&&(hi.y*=-1,hi.z*=-1),m.envMapRotation.value.setFromMatrix4(px.makeRotationFromEuler(hi)),m.flipEnvMap.value=S.isCubeTexture&&S.isRenderTargetTexture===!1?-1:1,m.reflectivity.value=p.reflectivity,m.ior.value=p.ior,m.refractionRatio.value=p.refractionRatio),p.lightMap&&(m.lightMap.value=p.lightMap,m.lightMapIntensity.value=p.lightMapIntensity,t(p.lightMap,m.lightMapTransform)),p.aoMap&&(m.aoMap.value=p.aoMap,m.aoMapIntensity.value=p.aoMapIntensity,t(p.aoMap,m.aoMapTransform))}function o(m,p){m.diffuse.value.copy(p.color),m.opacity.value=p.opacity,p.map&&(m.map.value=p.map,t(p.map,m.mapTransform))}function a(m,p){m.dashSize.value=p.dashSize,m.totalSize.value=p.dashSize+p.gapSize,m.scale.value=p.scale}function c(m,p,E,S){m.diffuse.value.copy(p.color),m.opacity.value=p.opacity,m.size.value=p.size*E,m.scale.value=S*.5,p.map&&(m.map.value=p.map,t(p.map,m.uvTransform)),p.alphaMap&&(m.alphaMap.value=p.alphaMap,t(p.alphaMap,m.alphaMapTransform)),p.alphaTest>0&&(m.alphaTest.value=p.alphaTest)}function l(m,p){m.diffuse.value.copy(p.color),m.opacity.value=p.opacity,m.rotation.value=p.rotation,p.map&&(m.map.value=p.map,t(p.map,m.mapTransform)),p.alphaMap&&(m.alphaMap.value=p.alphaMap,t(p.alphaMap,m.alphaMapTransform)),p.alphaTest>0&&(m.alphaTest.value=p.alphaTest)}function d(m,p){m.specular.value.copy(p.specular),m.shininess.value=Math.max(p.shininess,1e-4)}function u(m,p){p.gradientMap&&(m.gradientMap.value=p.gradientMap)}function h(m,p){m.metalness.value=p.metalness,p.metalnessMap&&(m.metalnessMap.value=p.metalnessMap,t(p.metalnessMap,m.metalnessMapTransform)),m.roughness.value=p.roughness,p.roughnessMap&&(m.roughnessMap.value=p.roughnessMap,t(p.roughnessMap,m.roughnessMapTransform)),p.envMap&&(m.envMapIntensity.value=p.envMapIntensity)}function f(m,p,E){m.ior.value=p.ior,p.sheen>0&&(m.sheenColor.value.copy(p.sheenColor).multiplyScalar(p.sheen),m.sheenRoughness.value=p.sheenRoughness,p.sheenColorMap&&(m.sheenColorMap.value=p.sheenColorMap,t(p.sheenColorMap,m.sheenColorMapTransform)),p.sheenRoughnessMap&&(m.sheenRoughnessMap.value=p.sheenRoughnessMap,t(p.sheenRoughnessMap,m.sheenRoughnessMapTransform))),p.clearcoat>0&&(m.clearcoat.value=p.clearcoat,m.clearcoatRoughness.value=p.clearcoatRoughness,p.clearcoatMap&&(m.clearcoatMap.value=p.clearcoatMap,t(p.clearcoatMap,m.clearcoatMapTransform)),p.clearcoatRoughnessMap&&(m.clearcoatRoughnessMap.value=p.clearcoatRoughnessMap,t(p.clearcoatRoughnessMap,m.clearcoatRoughnessMapTransform)),p.clearcoatNormalMap&&(m.clearcoatNormalMap.value=p.clearcoatNormalMap,t(p.clearcoatNormalMap,m.clearcoatNormalMapTransform),m.clearcoatNormalScale.value.copy(p.clearcoatNormalScale),p.side===Bt&&m.clearcoatNormalScale.value.negate())),p.dispersion>0&&(m.dispersion.value=p.dispersion),p.iridescence>0&&(m.iridescence.value=p.iridescence,m.iridescenceIOR.value=p.iridescenceIOR,m.iridescenceThicknessMinimum.value=p.iridescenceThicknessRange[0],m.iridescenceThicknessMaximum.value=p.iridescenceThicknessRange[1],p.iridescenceMap&&(m.iridescenceMap.value=p.iridescenceMap,t(p.iridescenceMap,m.iridescenceMapTransform)),p.iridescenceThicknessMap&&(m.iridescenceThicknessMap.value=p.iridescenceThicknessMap,t(p.iridescenceThicknessMap,m.iridescenceThicknessMapTransform))),p.transmission>0&&(m.transmission.value=p.transmission,m.transmissionSamplerMap.value=E.texture,m.transmissionSamplerSize.value.set(E.width,E.height),p.transmissionMap&&(m.transmissionMap.value=p.transmissionMap,t(p.transmissionMap,m.transmissionMapTransform)),m.thickness.value=p.thickness,p.thicknessMap&&(m.thicknessMap.value=p.thicknessMap,t(p.thicknessMap,m.thicknessMapTransform)),m.attenuationDistance.value=p.attenuationDistance,m.attenuationColor.value.copy(p.attenuationColor)),p.anisotropy>0&&(m.anisotropyVector.value.set(p.anisotropy*Math.cos(p.anisotropyRotation),p.anisotropy*Math.sin(p.anisotropyRotation)),p.anisotropyMap&&(m.anisotropyMap.value=p.anisotropyMap,t(p.anisotropyMap,m.anisotropyMapTransform))),m.specularIntensity.value=p.specularIntensity,m.specularColor.value.copy(p.specularColor),p.specularColorMap&&(m.specularColorMap.value=p.specularColorMap,t(p.specularColorMap,m.specularColorMapTransform)),p.specularIntensityMap&&(m.specularIntensityMap.value=p.specularIntensityMap,t(p.specularIntensityMap,m.specularIntensityMapTransform))}function g(m,p){p.matcap&&(m.matcap.value=p.matcap)}function _(m,p){const E=e.get(p).light;m.referencePosition.value.setFromMatrixPosition(E.matrixWorld),m.nearDistance.value=E.shadow.camera.near,m.farDistance.value=E.shadow.camera.far}return{refreshFogUniforms:n,refreshMaterialUniforms:s}}function gx(i,e,t,n){let s={},r={},o=[];const a=i.getParameter(i.MAX_UNIFORM_BUFFER_BINDINGS);function c(E,S){const y=S.program;n.uniformBlockBinding(E,y)}function l(E,S){let y=s[E.id];y===void 0&&(g(E),y=d(E),s[E.id]=y,E.addEventListener("dispose",m));const A=S.program;n.updateUBOMapping(E,A);const T=e.render.frame;r[E.id]!==T&&(h(E),r[E.id]=T)}function d(E){const S=u();E.__bindingPointIndex=S;const y=i.createBuffer(),A=E.__size,T=E.usage;return i.bindBuffer(i.UNIFORM_BUFFER,y),i.bufferData(i.UNIFORM_BUFFER,A,T),i.bindBuffer(i.UNIFORM_BUFFER,null),i.bindBufferBase(i.UNIFORM_BUFFER,S,y),y}function u(){for(let E=0;E<a;E++)if(o.indexOf(E)===-1)return o.push(E),E;return console.error("THREE.WebGLRenderer: Maximum number of simultaneously usable uniforms groups reached."),0}function h(E){const S=s[E.id],y=E.uniforms,A=E.__cache;i.bindBuffer(i.UNIFORM_BUFFER,S);for(let T=0,C=y.length;T<C;T++){const I=Array.isArray(y[T])?y[T]:[y[T]];for(let x=0,v=I.length;x<v;x++){const b=I[x];if(f(b,T,x,A)===!0){const P=b.__offset,N=Array.isArray(b.value)?b.value:[b.value];let k=0;for(let K=0;K<N.length;K++){const Q=N[K],J=_(Q);typeof Q=="number"||typeof Q=="boolean"?(b.__data[0]=Q,i.bufferSubData(i.UNIFORM_BUFFER,P+k,b.__data)):Q.isMatrix3?(b.__data[0]=Q.elements[0],b.__data[1]=Q.elements[1],b.__data[2]=Q.elements[2],b.__data[3]=0,b.__data[4]=Q.elements[3],b.__data[5]=Q.elements[4],b.__data[6]=Q.elements[5],b.__data[7]=0,b.__data[8]=Q.elements[6],b.__data[9]=Q.elements[7],b.__data[10]=Q.elements[8],b.__data[11]=0):(Q.toArray(b.__data,k),k+=J.storage/Float32Array.BYTES_PER_ELEMENT)}i.bufferSubData(i.UNIFORM_BUFFER,P,b.__data)}}}i.bindBuffer(i.UNIFORM_BUFFER,null)}function f(E,S,y,A){const T=E.value,C=S+"_"+y;if(A[C]===void 0)return typeof T=="number"||typeof T=="boolean"?A[C]=T:A[C]=T.clone(),!0;{const I=A[C];if(typeof T=="number"||typeof T=="boolean"){if(I!==T)return A[C]=T,!0}else if(I.equals(T)===!1)return I.copy(T),!0}return!1}function g(E){const S=E.uniforms;let y=0;const A=16;for(let C=0,I=S.length;C<I;C++){const x=Array.isArray(S[C])?S[C]:[S[C]];for(let v=0,b=x.length;v<b;v++){const P=x[v],N=Array.isArray(P.value)?P.value:[P.value];for(let k=0,K=N.length;k<K;k++){const Q=N[k],J=_(Q),z=y%A,F=z%J.boundary,w=z+F;y+=F,w!==0&&A-w<J.storage&&(y+=A-w),P.__data=new Float32Array(J.storage/Float32Array.BYTES_PER_ELEMENT),P.__offset=y,y+=J.storage}}}const T=y%A;return T>0&&(y+=A-T),E.__size=y,E.__cache={},this}function _(E){const S={boundary:0,storage:0};return typeof E=="number"||typeof E=="boolean"?(S.boundary=4,S.storage=4):E.isVector2?(S.boundary=8,S.storage=8):E.isVector3||E.isColor?(S.boundary=16,S.storage=12):E.isVector4?(S.boundary=16,S.storage=16):E.isMatrix3?(S.boundary=48,S.storage=48):E.isMatrix4?(S.boundary=64,S.storage=64):E.isTexture?console.warn("THREE.WebGLRenderer: Texture samplers can not be part of an uniforms group."):console.warn("THREE.WebGLRenderer: Unsupported uniform value type.",E),S}function m(E){const S=E.target;S.removeEventListener("dispose",m);const y=o.indexOf(S.__bindingPointIndex);o.splice(y,1),i.deleteBuffer(s[S.id]),delete s[S.id],delete r[S.id]}function p(){for(const E in s)i.deleteBuffer(s[E]);o=[],s={},r={}}return{bind:c,update:l,dispose:p}}class _x{constructor(e={}){const{canvas:t=Wm(),context:n=null,depth:s=!0,stencil:r=!1,alpha:o=!1,antialias:a=!1,premultipliedAlpha:c=!0,preserveDrawingBuffer:l=!1,powerPreference:d="default",failIfMajorPerformanceCaveat:u=!1,reverseDepthBuffer:h=!1}=e;this.isWebGLRenderer=!0;let f;if(n!==null){if(typeof WebGLRenderingContext<"u"&&n instanceof WebGLRenderingContext)throw new Error("THREE.WebGLRenderer: WebGL 1 is not supported since r163.");f=n.getContextAttributes().alpha}else f=o;const g=new Uint32Array(4),_=new Int32Array(4);let m=null,p=null;const E=[],S=[];this.domElement=t,this.debug={checkShaderErrors:!0,onShaderError:null},this.autoClear=!0,this.autoClearColor=!0,this.autoClearDepth=!0,this.autoClearStencil=!0,this.sortObjects=!0,this.clippingPlanes=[],this.localClippingEnabled=!1,this.toneMapping=Jn,this.toneMappingExposure=1,this.transmissionResolutionScale=1;const y=this;let A=!1;this._outputColorSpace=Ht;let T=0,C=0,I=null,x=-1,v=null;const b=new lt,P=new lt;let N=null;const k=new Oe(0);let K=0,Q=t.width,J=t.height,z=1,F=null,w=null;const V=new lt(0,0,Q,J),ee=new lt(0,0,Q,J);let se=!1;const X=new Bc;let te=!1,fe=!1;const le=new nt,_e=new nt,Te=new B,Se=new lt,Ie={background:null,fog:null,environment:null,overrideMaterial:null,isScene:!0};let je=!1;function ze(){return I===null?z:1}let O=n;function ut(R,j){return t.getContext(R,j)}try{const R={alpha:!0,depth:s,stencil:r,antialias:a,premultipliedAlpha:c,preserveDrawingBuffer:l,powerPreference:d,failIfMajorPerformanceCaveat:u};if("setAttribute"in t&&t.setAttribute("data-engine",`three.js r${Ac}`),t.addEventListener("webglcontextlost",de,!1),t.addEventListener("webglcontextrestored",he,!1),t.addEventListener("webglcontextcreationerror",ue,!1),O===null){const j="webgl2";if(O=ut(j,R),O===null)throw ut(j)?new Error("Error creating WebGL context with your selected attributes."):new Error("Error creating WebGL context.")}}catch(R){throw console.error("THREE.WebGLRenderer: "+R.message),R}let He,Xe,Ce,qe,q,ae,ve,L,M,Y,D,H,U,re,ce,pe,W,$,oe,xe,be,me,Le,G;function Ee(){He=new Cy(O),He.init(),me=new lx(O,He),Xe=new xy(O,He,e,me),Ce=new ax(O,He),Xe.reverseDepthBuffer&&h&&Ce.buffers.depth.setReversed(!0),qe=new Py(O),q=new $v,ae=new cx(O,He,Ce,q,Xe,me,qe),ve=new My(y),L=new Ay(y),M=new Fg(O),Le=new yy(O,M),Y=new Ry(O,M,qe,Le),D=new Iy(O,Y,M,qe),oe=new Ly(O,Xe,ae),pe=new Sy(q),H=new Yv(y,ve,L,He,Xe,Le,pe),U=new mx(y,q),re=new Zv,ce=new nx(He),$=new _y(y,ve,L,Ce,D,f,c),W=new rx(y,D,Xe),G=new gx(O,qe,Xe,Ce),xe=new vy(O,He,qe),be=new wy(O,He,qe),qe.programs=H.programs,y.capabilities=Xe,y.extensions=He,y.properties=q,y.renderLists=re,y.shadowMap=W,y.state=Ce,y.info=qe}Ee();const ge=new fx(y,O);this.xr=ge,this.getContext=function(){return O},this.getContextAttributes=function(){return O.getContextAttributes()},this.forceContextLoss=function(){const R=He.get("WEBGL_lose_context");R&&R.loseContext()},this.forceContextRestore=function(){const R=He.get("WEBGL_lose_context");R&&R.restoreContext()},this.getPixelRatio=function(){return z},this.setPixelRatio=function(R){R!==void 0&&(z=R,this.setSize(Q,J,!1))},this.getSize=function(R){return R.set(Q,J)},this.setSize=function(R,j,ne=!0){if(ge.isPresenting){console.warn("THREE.WebGLRenderer: Can't change size while VR device is presenting.");return}Q=R,J=j,t.width=Math.floor(R*z),t.height=Math.floor(j*z),ne===!0&&(t.style.width=R+"px",t.style.height=j+"px"),this.setViewport(0,0,R,j)},this.getDrawingBufferSize=function(R){return R.set(Q*z,J*z).floor()},this.setDrawingBufferSize=function(R,j,ne){Q=R,J=j,z=ne,t.width=Math.floor(R*ne),t.height=Math.floor(j*ne),this.setViewport(0,0,R,j)},this.getCurrentViewport=function(R){return R.copy(b)},this.getViewport=function(R){return R.copy(V)},this.setViewport=function(R,j,ne,ie){R.isVector4?V.set(R.x,R.y,R.z,R.w):V.set(R,j,ne,ie),Ce.viewport(b.copy(V).multiplyScalar(z).round())},this.getScissor=function(R){return R.copy(ee)},this.setScissor=function(R,j,ne,ie){R.isVector4?ee.set(R.x,R.y,R.z,R.w):ee.set(R,j,ne,ie),Ce.scissor(P.copy(ee).multiplyScalar(z).round())},this.getScissorTest=function(){return se},this.setScissorTest=function(R){Ce.setScissorTest(se=R)},this.setOpaqueSort=function(R){F=R},this.setTransparentSort=function(R){w=R},this.getClearColor=function(R){return R.copy($.getClearColor())},this.setClearColor=function(){$.setClearColor(...arguments)},this.getClearAlpha=function(){return $.getClearAlpha()},this.setClearAlpha=function(){$.setClearAlpha(...arguments)},this.clear=function(R=!0,j=!0,ne=!0){let ie=0;if(R){let Z=!1;if(I!==null){const ye=I.texture.format;Z=ye===Dc||ye===Ic||ye===Lc}if(Z){const ye=I.texture.type,Ae=ye===xn||ye===bi||ye===Os||ye===Bs||ye===Rc||ye===wc,Pe=$.getClearColor(),Re=$.getClearAlpha(),Fe=Pe.r,Be=Pe.g,De=Pe.b;Ae?(g[0]=Fe,g[1]=Be,g[2]=De,g[3]=Re,O.clearBufferuiv(O.COLOR,0,g)):(_[0]=Fe,_[1]=Be,_[2]=De,_[3]=Re,O.clearBufferiv(O.COLOR,0,_))}else ie|=O.COLOR_BUFFER_BIT}j&&(ie|=O.DEPTH_BUFFER_BIT),ne&&(ie|=O.STENCIL_BUFFER_BIT,this.state.buffers.stencil.setMask(4294967295)),O.clear(ie)},this.clearColor=function(){this.clear(!0,!1,!1)},this.clearDepth=function(){this.clear(!1,!0,!1)},this.clearStencil=function(){this.clear(!1,!1,!0)},this.dispose=function(){t.removeEventListener("webglcontextlost",de,!1),t.removeEventListener("webglcontextrestored",he,!1),t.removeEventListener("webglcontextcreationerror",ue,!1),$.dispose(),re.dispose(),ce.dispose(),q.dispose(),ve.dispose(),L.dispose(),D.dispose(),Le.dispose(),G.dispose(),H.dispose(),ge.dispose(),ge.removeEventListener("sessionstart",Vc),ge.removeEventListener("sessionend",Wc),si.stop()};function de(R){R.preventDefault(),console.log("THREE.WebGLRenderer: Context Lost."),A=!0}function he(){console.log("THREE.WebGLRenderer: Context Restored."),A=!1;const R=qe.autoReset,j=W.enabled,ne=W.autoUpdate,ie=W.needsUpdate,Z=W.type;Ee(),qe.autoReset=R,W.enabled=j,W.autoUpdate=ne,W.needsUpdate=ie,W.type=Z}function ue(R){console.error("THREE.WebGLRenderer: A WebGL context could not be created. Reason: ",R.statusMessage)}function we(R){const j=R.target;j.removeEventListener("dispose",we),Ue(j)}function Ue(R){at(R),q.remove(R)}function at(R){const j=q.get(R).programs;j!==void 0&&(j.forEach(function(ne){H.releaseProgram(ne)}),R.isShaderMaterial&&H.releaseShaderCache(R))}this.renderBufferDirect=function(R,j,ne,ie,Z,ye){j===null&&(j=Ie);const Ae=Z.isMesh&&Z.matrixWorld.determinant()<0,Pe=Td(R,j,ne,ie,Z);Ce.setMaterial(ie,Ae);let Re=ne.index,Fe=1;if(ie.wireframe===!0){if(Re=Y.getWireframeAttribute(ne),Re===void 0)return;Fe=2}const Be=ne.drawRange,De=ne.attributes.position;let Ke=Be.start*Fe,rt=(Be.start+Be.count)*Fe;ye!==null&&(Ke=Math.max(Ke,ye.start*Fe),rt=Math.min(rt,(ye.start+ye.count)*Fe)),Re!==null?(Ke=Math.max(Ke,0),rt=Math.min(rt,Re.count)):De!=null&&(Ke=Math.max(Ke,0),rt=Math.min(rt,De.count));const pt=rt-Ke;if(pt<0||pt===1/0)return;Le.setup(Z,ie,Pe,ne,Re);let mt,Qe=xe;if(Re!==null&&(mt=M.get(Re),Qe=be,Qe.setIndex(mt)),Z.isMesh)ie.wireframe===!0?(Ce.setLineWidth(ie.wireframeLinewidth*ze()),Qe.setMode(O.LINES)):Qe.setMode(O.TRIANGLES);else if(Z.isLine){let Ne=ie.linewidth;Ne===void 0&&(Ne=1),Ce.setLineWidth(Ne*ze()),Z.isLineSegments?Qe.setMode(O.LINES):Z.isLineLoop?Qe.setMode(O.LINE_LOOP):Qe.setMode(O.LINE_STRIP)}else Z.isPoints?Qe.setMode(O.POINTS):Z.isSprite&&Qe.setMode(O.TRIANGLES);if(Z.isBatchedMesh)if(Z._multiDrawInstances!==null)Qi("THREE.WebGLRenderer: renderMultiDrawInstances has been deprecated and will be removed in r184. Append to renderMultiDraw arguments and use indirection."),Qe.renderMultiDrawInstances(Z._multiDrawStarts,Z._multiDrawCounts,Z._multiDrawCount,Z._multiDrawInstances);else if(He.get("WEBGL_multi_draw"))Qe.renderMultiDraw(Z._multiDrawStarts,Z._multiDrawCounts,Z._multiDrawCount);else{const Ne=Z._multiDrawStarts,Tt=Z._multiDrawCounts,it=Z._multiDrawCount,sn=Re?M.get(Re).bytesPerElement:1,Ti=q.get(ie).currentProgram.getUniforms();for(let Xt=0;Xt<it;Xt++)Ti.setValue(O,"_gl_DrawID",Xt),Qe.render(Ne[Xt]/sn,Tt[Xt])}else if(Z.isInstancedMesh)Qe.renderInstances(Ke,pt,Z.count);else if(ne.isInstancedBufferGeometry){const Ne=ne._maxInstanceCount!==void 0?ne._maxInstanceCount:1/0,Tt=Math.min(ne.instanceCount,Ne);Qe.renderInstances(Ke,pt,Tt)}else Qe.render(Ke,pt)};function Je(R,j,ne){R.transparent===!0&&R.side===ln&&R.forceSinglePass===!1?(R.side=Bt,R.needsUpdate=!0,Ys(R,j,ne),R.side=ti,R.needsUpdate=!0,Ys(R,j,ne),R.side=ln):Ys(R,j,ne)}this.compile=function(R,j,ne=null){ne===null&&(ne=R),p=ce.get(ne),p.init(j),S.push(p),ne.traverseVisible(function(Z){Z.isLight&&Z.layers.test(j.layers)&&(p.pushLight(Z),Z.castShadow&&p.pushShadow(Z))}),R!==ne&&R.traverseVisible(function(Z){Z.isLight&&Z.layers.test(j.layers)&&(p.pushLight(Z),Z.castShadow&&p.pushShadow(Z))}),p.setupLights();const ie=new Set;return R.traverse(function(Z){if(!(Z.isMesh||Z.isPoints||Z.isLine||Z.isSprite))return;const ye=Z.material;if(ye)if(Array.isArray(ye))for(let Ae=0;Ae<ye.length;Ae++){const Pe=ye[Ae];Je(Pe,ne,Z),ie.add(Pe)}else Je(ye,ne,Z),ie.add(ye)}),p=S.pop(),ie},this.compileAsync=function(R,j,ne=null){const ie=this.compile(R,j,ne);return new Promise(Z=>{function ye(){if(ie.forEach(function(Ae){q.get(Ae).currentProgram.isReady()&&ie.delete(Ae)}),ie.size===0){Z(R);return}setTimeout(ye,10)}He.get("KHR_parallel_shader_compile")!==null?ye():setTimeout(ye,10)})};let nn=null;function En(R){nn&&nn(R)}function Vc(){si.stop()}function Wc(){si.start()}const si=new sd;si.setAnimationLoop(En),typeof self<"u"&&si.setContext(self),this.setAnimationLoop=function(R){nn=R,ge.setAnimationLoop(R),R===null?si.stop():si.start()},ge.addEventListener("sessionstart",Vc),ge.addEventListener("sessionend",Wc),this.render=function(R,j){if(j!==void 0&&j.isCamera!==!0){console.error("THREE.WebGLRenderer.render: camera is not an instance of THREE.Camera.");return}if(A===!0)return;if(R.matrixWorldAutoUpdate===!0&&R.updateMatrixWorld(),j.parent===null&&j.matrixWorldAutoUpdate===!0&&j.updateMatrixWorld(),ge.enabled===!0&&ge.isPresenting===!0&&(ge.cameraAutoUpdate===!0&&ge.updateCamera(j),j=ge.getCamera()),R.isScene===!0&&R.onBeforeRender(y,R,j,I),p=ce.get(R,S.length),p.init(j),S.push(p),_e.multiplyMatrices(j.projectionMatrix,j.matrixWorldInverse),X.setFromProjectionMatrix(_e),fe=this.localClippingEnabled,te=pe.init(this.clippingPlanes,fe),m=re.get(R,E.length),m.init(),E.push(m),ge.enabled===!0&&ge.isPresenting===!0){const ye=y.xr.getDepthSensingMesh();ye!==null&&uo(ye,j,-1/0,y.sortObjects)}uo(R,j,0,y.sortObjects),m.finish(),y.sortObjects===!0&&m.sort(F,w),je=ge.enabled===!1||ge.isPresenting===!1||ge.hasDepthSensing()===!1,je&&$.addToRenderList(m,R),this.info.render.frame++,te===!0&&pe.beginShadows();const ne=p.state.shadowsArray;W.render(ne,R,j),te===!0&&pe.endShadows(),this.info.autoReset===!0&&this.info.reset();const ie=m.opaque,Z=m.transmissive;if(p.setupLights(),j.isArrayCamera){const ye=j.cameras;if(Z.length>0)for(let Ae=0,Pe=ye.length;Ae<Pe;Ae++){const Re=ye[Ae];qc(ie,Z,R,Re)}je&&$.render(R);for(let Ae=0,Pe=ye.length;Ae<Pe;Ae++){const Re=ye[Ae];Xc(m,R,Re,Re.viewport)}}else Z.length>0&&qc(ie,Z,R,j),je&&$.render(R),Xc(m,R,j);I!==null&&C===0&&(ae.updateMultisampleRenderTarget(I),ae.updateRenderTargetMipmap(I)),R.isScene===!0&&R.onAfterRender(y,R,j),Le.resetDefaultState(),x=-1,v=null,S.pop(),S.length>0?(p=S[S.length-1],te===!0&&pe.setGlobalState(y.clippingPlanes,p.state.camera)):p=null,E.pop(),E.length>0?m=E[E.length-1]:m=null};function uo(R,j,ne,ie){if(R.visible===!1)return;if(R.layers.test(j.layers)){if(R.isGroup)ne=R.renderOrder;else if(R.isLOD)R.autoUpdate===!0&&R.update(j);else if(R.isLight)p.pushLight(R),R.castShadow&&p.pushShadow(R);else if(R.isSprite){if(!R.frustumCulled||X.intersectsSprite(R)){ie&&Se.setFromMatrixPosition(R.matrixWorld).applyMatrix4(_e);const Ae=D.update(R),Pe=R.material;Pe.visible&&m.push(R,Ae,Pe,ne,Se.z,null)}}else if((R.isMesh||R.isLine||R.isPoints)&&(!R.frustumCulled||X.intersectsObject(R))){const Ae=D.update(R),Pe=R.material;if(ie&&(R.boundingSphere!==void 0?(R.boundingSphere===null&&R.computeBoundingSphere(),Se.copy(R.boundingSphere.center)):(Ae.boundingSphere===null&&Ae.computeBoundingSphere(),Se.copy(Ae.boundingSphere.center)),Se.applyMatrix4(R.matrixWorld).applyMatrix4(_e)),Array.isArray(Pe)){const Re=Ae.groups;for(let Fe=0,Be=Re.length;Fe<Be;Fe++){const De=Re[Fe],Ke=Pe[De.materialIndex];Ke&&Ke.visible&&m.push(R,Ae,Ke,ne,Se.z,De)}}else Pe.visible&&m.push(R,Ae,Pe,ne,Se.z,null)}}const ye=R.children;for(let Ae=0,Pe=ye.length;Ae<Pe;Ae++)uo(ye[Ae],j,ne,ie)}function Xc(R,j,ne,ie){const Z=R.opaque,ye=R.transmissive,Ae=R.transparent;p.setupLightsView(ne),te===!0&&pe.setGlobalState(y.clippingPlanes,ne),ie&&Ce.viewport(b.copy(ie)),Z.length>0&&qs(Z,j,ne),ye.length>0&&qs(ye,j,ne),Ae.length>0&&qs(Ae,j,ne),Ce.buffers.depth.setTest(!0),Ce.buffers.depth.setMask(!0),Ce.buffers.color.setMask(!0),Ce.setPolygonOffset(!1)}function qc(R,j,ne,ie){if((ne.isScene===!0?ne.overrideMaterial:null)!==null)return;p.state.transmissionRenderTarget[ie.id]===void 0&&(p.state.transmissionRenderTarget[ie.id]=new Ei(1,1,{generateMipmaps:!0,type:He.has("EXT_color_buffer_half_float")||He.has("EXT_color_buffer_float")?Ws:xn,minFilter:_i,samples:4,stencilBuffer:r,resolveDepthBuffer:!1,resolveStencilBuffer:!1,colorSpace:tt.workingColorSpace}));const ye=p.state.transmissionRenderTarget[ie.id],Ae=ie.viewport||b;ye.setSize(Ae.z*y.transmissionResolutionScale,Ae.w*y.transmissionResolutionScale);const Pe=y.getRenderTarget();y.setRenderTarget(ye),y.getClearColor(k),K=y.getClearAlpha(),K<1&&y.setClearColor(16777215,.5),y.clear(),je&&$.render(ne);const Re=y.toneMapping;y.toneMapping=Jn;const Fe=ie.viewport;if(ie.viewport!==void 0&&(ie.viewport=void 0),p.setupLightsView(ie),te===!0&&pe.setGlobalState(y.clippingPlanes,ie),qs(R,ne,ie),ae.updateMultisampleRenderTarget(ye),ae.updateRenderTargetMipmap(ye),He.has("WEBGL_multisampled_render_to_texture")===!1){let Be=!1;for(let De=0,Ke=j.length;De<Ke;De++){const rt=j[De],pt=rt.object,mt=rt.geometry,Qe=rt.material,Ne=rt.group;if(Qe.side===ln&&pt.layers.test(ie.layers)){const Tt=Qe.side;Qe.side=Bt,Qe.needsUpdate=!0,Yc(pt,ne,ie,mt,Qe,Ne),Qe.side=Tt,Qe.needsUpdate=!0,Be=!0}}Be===!0&&(ae.updateMultisampleRenderTarget(ye),ae.updateRenderTargetMipmap(ye))}y.setRenderTarget(Pe),y.setClearColor(k,K),Fe!==void 0&&(ie.viewport=Fe),y.toneMapping=Re}function qs(R,j,ne){const ie=j.isScene===!0?j.overrideMaterial:null;for(let Z=0,ye=R.length;Z<ye;Z++){const Ae=R[Z],Pe=Ae.object,Re=Ae.geometry,Fe=Ae.group;let Be=Ae.material;Be.allowOverride===!0&&ie!==null&&(Be=ie),Pe.layers.test(ne.layers)&&Yc(Pe,j,ne,Re,Be,Fe)}}function Yc(R,j,ne,ie,Z,ye){R.onBeforeRender(y,j,ne,ie,Z,ye),R.modelViewMatrix.multiplyMatrices(ne.matrixWorldInverse,R.matrixWorld),R.normalMatrix.getNormalMatrix(R.modelViewMatrix),Z.onBeforeRender(y,j,ne,ie,R,ye),Z.transparent===!0&&Z.side===ln&&Z.forceSinglePass===!1?(Z.side=Bt,Z.needsUpdate=!0,y.renderBufferDirect(ne,j,ie,Z,R,ye),Z.side=ti,Z.needsUpdate=!0,y.renderBufferDirect(ne,j,ie,Z,R,ye),Z.side=ln):y.renderBufferDirect(ne,j,ie,Z,R,ye),R.onAfterRender(y,j,ne,ie,Z,ye)}function Ys(R,j,ne){j.isScene!==!0&&(j=Ie);const ie=q.get(R),Z=p.state.lights,ye=p.state.shadowsArray,Ae=Z.state.version,Pe=H.getParameters(R,Z.state,ye,j,ne),Re=H.getProgramCacheKey(Pe);let Fe=ie.programs;ie.environment=R.isMeshStandardMaterial?j.environment:null,ie.fog=j.fog,ie.envMap=(R.isMeshStandardMaterial?L:ve).get(R.envMap||ie.environment),ie.envMapRotation=ie.environment!==null&&R.envMap===null?j.environmentRotation:R.envMapRotation,Fe===void 0&&(R.addEventListener("dispose",we),Fe=new Map,ie.programs=Fe);let Be=Fe.get(Re);if(Be!==void 0){if(ie.currentProgram===Be&&ie.lightsStateVersion===Ae)return jc(R,Pe),Be}else Pe.uniforms=H.getUniforms(R),R.onBeforeCompile(Pe,y),Be=H.acquireProgram(Pe,Re),Fe.set(Re,Be),ie.uniforms=Pe.uniforms;const De=ie.uniforms;return(!R.isShaderMaterial&&!R.isRawShaderMaterial||R.clipping===!0)&&(De.clippingPlanes=pe.uniform),jc(R,Pe),ie.needsLights=Cd(R),ie.lightsStateVersion=Ae,ie.needsLights&&(De.ambientLightColor.value=Z.state.ambient,De.lightProbe.value=Z.state.probe,De.directionalLights.value=Z.state.directional,De.directionalLightShadows.value=Z.state.directionalShadow,De.spotLights.value=Z.state.spot,De.spotLightShadows.value=Z.state.spotShadow,De.rectAreaLights.value=Z.state.rectArea,De.ltc_1.value=Z.state.rectAreaLTC1,De.ltc_2.value=Z.state.rectAreaLTC2,De.pointLights.value=Z.state.point,De.pointLightShadows.value=Z.state.pointShadow,De.hemisphereLights.value=Z.state.hemi,De.directionalShadowMap.value=Z.state.directionalShadowMap,De.directionalShadowMatrix.value=Z.state.directionalShadowMatrix,De.spotShadowMap.value=Z.state.spotShadowMap,De.spotLightMatrix.value=Z.state.spotLightMatrix,De.spotLightMap.value=Z.state.spotLightMap,De.pointShadowMap.value=Z.state.pointShadowMap,De.pointShadowMatrix.value=Z.state.pointShadowMatrix),ie.currentProgram=Be,ie.uniformsList=null,Be}function $c(R){if(R.uniformsList===null){const j=R.currentProgram.getUniforms();R.uniformsList=Hr.seqWithValue(j.seq,R.uniforms)}return R.uniformsList}function jc(R,j){const ne=q.get(R);ne.outputColorSpace=j.outputColorSpace,ne.batching=j.batching,ne.batchingColor=j.batchingColor,ne.instancing=j.instancing,ne.instancingColor=j.instancingColor,ne.instancingMorph=j.instancingMorph,ne.skinning=j.skinning,ne.morphTargets=j.morphTargets,ne.morphNormals=j.morphNormals,ne.morphColors=j.morphColors,ne.morphTargetsCount=j.morphTargetsCount,ne.numClippingPlanes=j.numClippingPlanes,ne.numIntersection=j.numClipIntersection,ne.vertexAlphas=j.vertexAlphas,ne.vertexTangents=j.vertexTangents,ne.toneMapping=j.toneMapping}function Td(R,j,ne,ie,Z){j.isScene!==!0&&(j=Ie),ae.resetTextureUnits();const ye=j.fog,Ae=ie.isMeshStandardMaterial?j.environment:null,Pe=I===null?y.outputColorSpace:I.isXRRenderTarget===!0?I.texture.colorSpace:os,Re=(ie.isMeshStandardMaterial?L:ve).get(ie.envMap||Ae),Fe=ie.vertexColors===!0&&!!ne.attributes.color&&ne.attributes.color.itemSize===4,Be=!!ne.attributes.tangent&&(!!ie.normalMap||ie.anisotropy>0),De=!!ne.morphAttributes.position,Ke=!!ne.morphAttributes.normal,rt=!!ne.morphAttributes.color;let pt=Jn;ie.toneMapped&&(I===null||I.isXRRenderTarget===!0)&&(pt=y.toneMapping);const mt=ne.morphAttributes.position||ne.morphAttributes.normal||ne.morphAttributes.color,Qe=mt!==void 0?mt.length:0,Ne=q.get(ie),Tt=p.state.lights;if(te===!0&&(fe===!0||R!==v)){const Nt=R===v&&ie.id===x;pe.setState(ie,R,Nt)}let it=!1;ie.version===Ne.__version?(Ne.needsLights&&Ne.lightsStateVersion!==Tt.state.version||Ne.outputColorSpace!==Pe||Z.isBatchedMesh&&Ne.batching===!1||!Z.isBatchedMesh&&Ne.batching===!0||Z.isBatchedMesh&&Ne.batchingColor===!0&&Z.colorTexture===null||Z.isBatchedMesh&&Ne.batchingColor===!1&&Z.colorTexture!==null||Z.isInstancedMesh&&Ne.instancing===!1||!Z.isInstancedMesh&&Ne.instancing===!0||Z.isSkinnedMesh&&Ne.skinning===!1||!Z.isSkinnedMesh&&Ne.skinning===!0||Z.isInstancedMesh&&Ne.instancingColor===!0&&Z.instanceColor===null||Z.isInstancedMesh&&Ne.instancingColor===!1&&Z.instanceColor!==null||Z.isInstancedMesh&&Ne.instancingMorph===!0&&Z.morphTexture===null||Z.isInstancedMesh&&Ne.instancingMorph===!1&&Z.morphTexture!==null||Ne.envMap!==Re||ie.fog===!0&&Ne.fog!==ye||Ne.numClippingPlanes!==void 0&&(Ne.numClippingPlanes!==pe.numPlanes||Ne.numIntersection!==pe.numIntersection)||Ne.vertexAlphas!==Fe||Ne.vertexTangents!==Be||Ne.morphTargets!==De||Ne.morphNormals!==Ke||Ne.morphColors!==rt||Ne.toneMapping!==pt||Ne.morphTargetsCount!==Qe)&&(it=!0):(it=!0,Ne.__version=ie.version);let sn=Ne.currentProgram;it===!0&&(sn=Ys(ie,j,Z));let Ti=!1,Xt=!1,ds=!1;const ft=sn.getUniforms(),Zt=Ne.uniforms;if(Ce.useProgram(sn.program)&&(Ti=!0,Xt=!0,ds=!0),ie.id!==x&&(x=ie.id,Xt=!0),Ti||v!==R){Ce.buffers.depth.getReversed()?(le.copy(R.projectionMatrix),qm(le),Ym(le),ft.setValue(O,"projectionMatrix",le)):ft.setValue(O,"projectionMatrix",R.projectionMatrix),ft.setValue(O,"viewMatrix",R.matrixWorldInverse);const kt=ft.map.cameraPosition;kt!==void 0&&kt.setValue(O,Te.setFromMatrixPosition(R.matrixWorld)),Xe.logarithmicDepthBuffer&&ft.setValue(O,"logDepthBufFC",2/(Math.log(R.far+1)/Math.LN2)),(ie.isMeshPhongMaterial||ie.isMeshToonMaterial||ie.isMeshLambertMaterial||ie.isMeshBasicMaterial||ie.isMeshStandardMaterial||ie.isShaderMaterial)&&ft.setValue(O,"isOrthographic",R.isOrthographicCamera===!0),v!==R&&(v=R,Xt=!0,ds=!0)}if(Z.isSkinnedMesh){ft.setOptional(O,Z,"bindMatrix"),ft.setOptional(O,Z,"bindMatrixInverse");const Nt=Z.skeleton;Nt&&(Nt.boneTexture===null&&Nt.computeBoneTexture(),ft.setValue(O,"boneTexture",Nt.boneTexture,ae))}Z.isBatchedMesh&&(ft.setOptional(O,Z,"batchingTexture"),ft.setValue(O,"batchingTexture",Z._matricesTexture,ae),ft.setOptional(O,Z,"batchingIdTexture"),ft.setValue(O,"batchingIdTexture",Z._indirectTexture,ae),ft.setOptional(O,Z,"batchingColorTexture"),Z._colorsTexture!==null&&ft.setValue(O,"batchingColorTexture",Z._colorsTexture,ae));const Kt=ne.morphAttributes;if((Kt.position!==void 0||Kt.normal!==void 0||Kt.color!==void 0)&&oe.update(Z,ne,sn),(Xt||Ne.receiveShadow!==Z.receiveShadow)&&(Ne.receiveShadow=Z.receiveShadow,ft.setValue(O,"receiveShadow",Z.receiveShadow)),ie.isMeshGouraudMaterial&&ie.envMap!==null&&(Zt.envMap.value=Re,Zt.flipEnvMap.value=Re.isCubeTexture&&Re.isRenderTargetTexture===!1?-1:1),ie.isMeshStandardMaterial&&ie.envMap===null&&j.environment!==null&&(Zt.envMapIntensity.value=j.environmentIntensity),Xt&&(ft.setValue(O,"toneMappingExposure",y.toneMappingExposure),Ne.needsLights&&Ad(Zt,ds),ye&&ie.fog===!0&&U.refreshFogUniforms(Zt,ye),U.refreshMaterialUniforms(Zt,ie,z,J,p.state.transmissionRenderTarget[R.id]),Hr.upload(O,$c(Ne),Zt,ae)),ie.isShaderMaterial&&ie.uniformsNeedUpdate===!0&&(Hr.upload(O,$c(Ne),Zt,ae),ie.uniformsNeedUpdate=!1),ie.isSpriteMaterial&&ft.setValue(O,"center",Z.center),ft.setValue(O,"modelViewMatrix",Z.modelViewMatrix),ft.setValue(O,"normalMatrix",Z.normalMatrix),ft.setValue(O,"modelMatrix",Z.matrixWorld),ie.isShaderMaterial||ie.isRawShaderMaterial){const Nt=ie.uniformsGroups;for(let kt=0,ho=Nt.length;kt<ho;kt++){const ri=Nt[kt];G.update(ri,sn),G.bind(ri,sn)}}return sn}function Ad(R,j){R.ambientLightColor.needsUpdate=j,R.lightProbe.needsUpdate=j,R.directionalLights.needsUpdate=j,R.directionalLightShadows.needsUpdate=j,R.pointLights.needsUpdate=j,R.pointLightShadows.needsUpdate=j,R.spotLights.needsUpdate=j,R.spotLightShadows.needsUpdate=j,R.rectAreaLights.needsUpdate=j,R.hemisphereLights.needsUpdate=j}function Cd(R){return R.isMeshLambertMaterial||R.isMeshToonMaterial||R.isMeshPhongMaterial||R.isMeshStandardMaterial||R.isShadowMaterial||R.isShaderMaterial&&R.lights===!0}this.getActiveCubeFace=function(){return T},this.getActiveMipmapLevel=function(){return C},this.getRenderTarget=function(){return I},this.setRenderTargetTextures=function(R,j,ne){const ie=q.get(R);ie.__autoAllocateDepthBuffer=R.resolveDepthBuffer===!1,ie.__autoAllocateDepthBuffer===!1&&(ie.__useRenderToTexture=!1),q.get(R.texture).__webglTexture=j,q.get(R.depthTexture).__webglTexture=ie.__autoAllocateDepthBuffer?void 0:ne,ie.__hasExternalTextures=!0},this.setRenderTargetFramebuffer=function(R,j){const ne=q.get(R);ne.__webglFramebuffer=j,ne.__useDefaultFramebuffer=j===void 0};const Rd=O.createFramebuffer();this.setRenderTarget=function(R,j=0,ne=0){I=R,T=j,C=ne;let ie=!0,Z=null,ye=!1,Ae=!1;if(R){const Re=q.get(R);if(Re.__useDefaultFramebuffer!==void 0)Ce.bindFramebuffer(O.FRAMEBUFFER,null),ie=!1;else if(Re.__webglFramebuffer===void 0)ae.setupRenderTarget(R);else if(Re.__hasExternalTextures)ae.rebindTextures(R,q.get(R.texture).__webglTexture,q.get(R.depthTexture).__webglTexture);else if(R.depthBuffer){const De=R.depthTexture;if(Re.__boundDepthTexture!==De){if(De!==null&&q.has(De)&&(R.width!==De.image.width||R.height!==De.image.height))throw new Error("WebGLRenderTarget: Attached DepthTexture is initialized to the incorrect size.");ae.setupDepthRenderbuffer(R)}}const Fe=R.texture;(Fe.isData3DTexture||Fe.isDataArrayTexture||Fe.isCompressedArrayTexture)&&(Ae=!0);const Be=q.get(R).__webglFramebuffer;R.isWebGLCubeRenderTarget?(Array.isArray(Be[j])?Z=Be[j][ne]:Z=Be[j],ye=!0):R.samples>0&&ae.useMultisampledRTT(R)===!1?Z=q.get(R).__webglMultisampledFramebuffer:Array.isArray(Be)?Z=Be[ne]:Z=Be,b.copy(R.viewport),P.copy(R.scissor),N=R.scissorTest}else b.copy(V).multiplyScalar(z).floor(),P.copy(ee).multiplyScalar(z).floor(),N=se;if(ne!==0&&(Z=Rd),Ce.bindFramebuffer(O.FRAMEBUFFER,Z)&&ie&&Ce.drawBuffers(R,Z),Ce.viewport(b),Ce.scissor(P),Ce.setScissorTest(N),ye){const Re=q.get(R.texture);O.framebufferTexture2D(O.FRAMEBUFFER,O.COLOR_ATTACHMENT0,O.TEXTURE_CUBE_MAP_POSITIVE_X+j,Re.__webglTexture,ne)}else if(Ae){const Re=q.get(R.texture),Fe=j;O.framebufferTextureLayer(O.FRAMEBUFFER,O.COLOR_ATTACHMENT0,Re.__webglTexture,ne,Fe)}else if(R!==null&&ne!==0){const Re=q.get(R.texture);O.framebufferTexture2D(O.FRAMEBUFFER,O.COLOR_ATTACHMENT0,O.TEXTURE_2D,Re.__webglTexture,ne)}x=-1},this.readRenderTargetPixels=function(R,j,ne,ie,Z,ye,Ae,Pe=0){if(!(R&&R.isWebGLRenderTarget)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");return}let Re=q.get(R).__webglFramebuffer;if(R.isWebGLCubeRenderTarget&&Ae!==void 0&&(Re=Re[Ae]),Re){Ce.bindFramebuffer(O.FRAMEBUFFER,Re);try{const Fe=R.textures[Pe],Be=Fe.format,De=Fe.type;if(!Xe.textureFormatReadable(Be)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in RGBA or implementation defined format.");return}if(!Xe.textureTypeReadable(De)){console.error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not in UnsignedByteType or implementation defined type.");return}j>=0&&j<=R.width-ie&&ne>=0&&ne<=R.height-Z&&(R.textures.length>1&&O.readBuffer(O.COLOR_ATTACHMENT0+Pe),O.readPixels(j,ne,ie,Z,me.convert(Be),me.convert(De),ye))}finally{const Fe=I!==null?q.get(I).__webglFramebuffer:null;Ce.bindFramebuffer(O.FRAMEBUFFER,Fe)}}},this.readRenderTargetPixelsAsync=async function(R,j,ne,ie,Z,ye,Ae,Pe=0){if(!(R&&R.isWebGLRenderTarget))throw new Error("THREE.WebGLRenderer.readRenderTargetPixels: renderTarget is not THREE.WebGLRenderTarget.");let Re=q.get(R).__webglFramebuffer;if(R.isWebGLCubeRenderTarget&&Ae!==void 0&&(Re=Re[Ae]),Re)if(j>=0&&j<=R.width-ie&&ne>=0&&ne<=R.height-Z){Ce.bindFramebuffer(O.FRAMEBUFFER,Re);const Fe=R.textures[Pe],Be=Fe.format,De=Fe.type;if(!Xe.textureFormatReadable(Be))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in RGBA or implementation defined format.");if(!Xe.textureTypeReadable(De))throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: renderTarget is not in UnsignedByteType or implementation defined type.");const Ke=O.createBuffer();O.bindBuffer(O.PIXEL_PACK_BUFFER,Ke),O.bufferData(O.PIXEL_PACK_BUFFER,ye.byteLength,O.STREAM_READ),R.textures.length>1&&O.readBuffer(O.COLOR_ATTACHMENT0+Pe),O.readPixels(j,ne,ie,Z,me.convert(Be),me.convert(De),0);const rt=I!==null?q.get(I).__webglFramebuffer:null;Ce.bindFramebuffer(O.FRAMEBUFFER,rt);const pt=O.fenceSync(O.SYNC_GPU_COMMANDS_COMPLETE,0);return O.flush(),await Xm(O,pt,4),O.bindBuffer(O.PIXEL_PACK_BUFFER,Ke),O.getBufferSubData(O.PIXEL_PACK_BUFFER,0,ye),O.deleteBuffer(Ke),O.deleteSync(pt),ye}else throw new Error("THREE.WebGLRenderer.readRenderTargetPixelsAsync: requested read bounds are out of range.")},this.copyFramebufferToTexture=function(R,j=null,ne=0){const ie=Math.pow(2,-ne),Z=Math.floor(R.image.width*ie),ye=Math.floor(R.image.height*ie),Ae=j!==null?j.x:0,Pe=j!==null?j.y:0;ae.setTexture2D(R,0),O.copyTexSubImage2D(O.TEXTURE_2D,ne,0,0,Ae,Pe,Z,ye),Ce.unbindTexture()};const wd=O.createFramebuffer(),Pd=O.createFramebuffer();this.copyTextureToTexture=function(R,j,ne=null,ie=null,Z=0,ye=null){ye===null&&(Z!==0?(Qi("WebGLRenderer: copyTextureToTexture function signature has changed to support src and dst mipmap levels."),ye=Z,Z=0):ye=0);let Ae,Pe,Re,Fe,Be,De,Ke,rt,pt;const mt=R.isCompressedTexture?R.mipmaps[ye]:R.image;if(ne!==null)Ae=ne.max.x-ne.min.x,Pe=ne.max.y-ne.min.y,Re=ne.isBox3?ne.max.z-ne.min.z:1,Fe=ne.min.x,Be=ne.min.y,De=ne.isBox3?ne.min.z:0;else{const Kt=Math.pow(2,-Z);Ae=Math.floor(mt.width*Kt),Pe=Math.floor(mt.height*Kt),R.isDataArrayTexture?Re=mt.depth:R.isData3DTexture?Re=Math.floor(mt.depth*Kt):Re=1,Fe=0,Be=0,De=0}ie!==null?(Ke=ie.x,rt=ie.y,pt=ie.z):(Ke=0,rt=0,pt=0);const Qe=me.convert(j.format),Ne=me.convert(j.type);let Tt;j.isData3DTexture?(ae.setTexture3D(j,0),Tt=O.TEXTURE_3D):j.isDataArrayTexture||j.isCompressedArrayTexture?(ae.setTexture2DArray(j,0),Tt=O.TEXTURE_2D_ARRAY):(ae.setTexture2D(j,0),Tt=O.TEXTURE_2D),O.pixelStorei(O.UNPACK_FLIP_Y_WEBGL,j.flipY),O.pixelStorei(O.UNPACK_PREMULTIPLY_ALPHA_WEBGL,j.premultiplyAlpha),O.pixelStorei(O.UNPACK_ALIGNMENT,j.unpackAlignment);const it=O.getParameter(O.UNPACK_ROW_LENGTH),sn=O.getParameter(O.UNPACK_IMAGE_HEIGHT),Ti=O.getParameter(O.UNPACK_SKIP_PIXELS),Xt=O.getParameter(O.UNPACK_SKIP_ROWS),ds=O.getParameter(O.UNPACK_SKIP_IMAGES);O.pixelStorei(O.UNPACK_ROW_LENGTH,mt.width),O.pixelStorei(O.UNPACK_IMAGE_HEIGHT,mt.height),O.pixelStorei(O.UNPACK_SKIP_PIXELS,Fe),O.pixelStorei(O.UNPACK_SKIP_ROWS,Be),O.pixelStorei(O.UNPACK_SKIP_IMAGES,De);const ft=R.isDataArrayTexture||R.isData3DTexture,Zt=j.isDataArrayTexture||j.isData3DTexture;if(R.isDepthTexture){const Kt=q.get(R),Nt=q.get(j),kt=q.get(Kt.__renderTarget),ho=q.get(Nt.__renderTarget);Ce.bindFramebuffer(O.READ_FRAMEBUFFER,kt.__webglFramebuffer),Ce.bindFramebuffer(O.DRAW_FRAMEBUFFER,ho.__webglFramebuffer);for(let ri=0;ri<Re;ri++)ft&&(O.framebufferTextureLayer(O.READ_FRAMEBUFFER,O.COLOR_ATTACHMENT0,q.get(R).__webglTexture,Z,De+ri),O.framebufferTextureLayer(O.DRAW_FRAMEBUFFER,O.COLOR_ATTACHMENT0,q.get(j).__webglTexture,ye,pt+ri)),O.blitFramebuffer(Fe,Be,Ae,Pe,Ke,rt,Ae,Pe,O.DEPTH_BUFFER_BIT,O.NEAREST);Ce.bindFramebuffer(O.READ_FRAMEBUFFER,null),Ce.bindFramebuffer(O.DRAW_FRAMEBUFFER,null)}else if(Z!==0||R.isRenderTargetTexture||q.has(R)){const Kt=q.get(R),Nt=q.get(j);Ce.bindFramebuffer(O.READ_FRAMEBUFFER,wd),Ce.bindFramebuffer(O.DRAW_FRAMEBUFFER,Pd);for(let kt=0;kt<Re;kt++)ft?O.framebufferTextureLayer(O.READ_FRAMEBUFFER,O.COLOR_ATTACHMENT0,Kt.__webglTexture,Z,De+kt):O.framebufferTexture2D(O.READ_FRAMEBUFFER,O.COLOR_ATTACHMENT0,O.TEXTURE_2D,Kt.__webglTexture,Z),Zt?O.framebufferTextureLayer(O.DRAW_FRAMEBUFFER,O.COLOR_ATTACHMENT0,Nt.__webglTexture,ye,pt+kt):O.framebufferTexture2D(O.DRAW_FRAMEBUFFER,O.COLOR_ATTACHMENT0,O.TEXTURE_2D,Nt.__webglTexture,ye),Z!==0?O.blitFramebuffer(Fe,Be,Ae,Pe,Ke,rt,Ae,Pe,O.COLOR_BUFFER_BIT,O.NEAREST):Zt?O.copyTexSubImage3D(Tt,ye,Ke,rt,pt+kt,Fe,Be,Ae,Pe):O.copyTexSubImage2D(Tt,ye,Ke,rt,Fe,Be,Ae,Pe);Ce.bindFramebuffer(O.READ_FRAMEBUFFER,null),Ce.bindFramebuffer(O.DRAW_FRAMEBUFFER,null)}else Zt?R.isDataTexture||R.isData3DTexture?O.texSubImage3D(Tt,ye,Ke,rt,pt,Ae,Pe,Re,Qe,Ne,mt.data):j.isCompressedArrayTexture?O.compressedTexSubImage3D(Tt,ye,Ke,rt,pt,Ae,Pe,Re,Qe,mt.data):O.texSubImage3D(Tt,ye,Ke,rt,pt,Ae,Pe,Re,Qe,Ne,mt):R.isDataTexture?O.texSubImage2D(O.TEXTURE_2D,ye,Ke,rt,Ae,Pe,Qe,Ne,mt.data):R.isCompressedTexture?O.compressedTexSubImage2D(O.TEXTURE_2D,ye,Ke,rt,mt.width,mt.height,Qe,mt.data):O.texSubImage2D(O.TEXTURE_2D,ye,Ke,rt,Ae,Pe,Qe,Ne,mt);O.pixelStorei(O.UNPACK_ROW_LENGTH,it),O.pixelStorei(O.UNPACK_IMAGE_HEIGHT,sn),O.pixelStorei(O.UNPACK_SKIP_PIXELS,Ti),O.pixelStorei(O.UNPACK_SKIP_ROWS,Xt),O.pixelStorei(O.UNPACK_SKIP_IMAGES,ds),ye===0&&j.generateMipmaps&&O.generateMipmap(Tt),Ce.unbindTexture()},this.copyTextureToTexture3D=function(R,j,ne=null,ie=null,Z=0){return Qi('WebGLRenderer: copyTextureToTexture3D function has been deprecated. Use "copyTextureToTexture" instead.'),this.copyTextureToTexture(R,j,ne,ie,Z)},this.initRenderTarget=function(R){q.get(R).__webglFramebuffer===void 0&&ae.setupRenderTarget(R)},this.initTexture=function(R){R.isCubeTexture?ae.setTextureCube(R,0):R.isData3DTexture?ae.setTexture3D(R,0):R.isDataArrayTexture||R.isCompressedArrayTexture?ae.setTexture2DArray(R,0):ae.setTexture2D(R,0),Ce.unbindTexture()},this.resetState=function(){T=0,C=0,I=null,Ce.reset(),Le.reset()},typeof __THREE_DEVTOOLS__<"u"&&__THREE_DEVTOOLS__.dispatchEvent(new CustomEvent("observe",{detail:this}))}get coordinateSystem(){return Dn}get outputColorSpace(){return this._outputColorSpace}set outputColorSpace(e){this._outputColorSpace=e;const t=this.getContext();t.drawingBufferColorSpace=tt._getDrawingBufferColorSpace(e),t.unpackColorSpace=tt._getUnpackColorSpace()}}const vi=1e-9,ld=1e-5,yx=48,vx=20,xx=.5;function Sx(i){return i>=vx?Number.POSITIVE_INFINITY:Math.sinh(i)}function Mx(i,e,t){if(!Number.isFinite(i)||!Number.isFinite(e)||!Number.isFinite(t)||!(i>ld)||!(t>Math.abs(e)+vi))return null;const n=t*t-e*e;if(!(n>i*i+vi))return null;const s=Math.sqrt(n),r=c=>{if(!Number.isFinite(c)||!(c>vi))return Number.POSITIVE_INFINITY;const l=i/(2*c);return 2*c*Sx(l)-s};let o=Math.max(i*1e-6,vi),a=Math.max(i,s,.001);for(;!(r(a)<0)&&a<1e9;)a*=2;if(!(r(a)<0))return null;for(let c=0;c<yx;c+=1){const l=.5*(o+a);r(l)>0?o=l:a=l}return a}function bx(i,e,t,n){const s=t.x-e.x,r=t.y-e.y,o=t.z-e.z;for(let a=0;a<=n;a+=1){const c=a/n,l=a*3;i[l]=e.x+s*c,i[l+1]=e.y+r*c,i[l+2]=e.z+o*c}}function sa(i,e,t,n,s,r){const o=t.x-e.x,a=t.y-e.y,c=t.z-e.z,l=Math.hypot(o,a,c),d=Math.max(0,n-l)*xx;for(let u=0;u<=r;u+=1){const h=u/r,f=d*4*h*(1-h),g=u*3;i[g]=e.x+o*h-s.x*f,i[g+1]=e.y+a*h-s.y*f,i[g+2]=e.z+c*h-s.z*f}}function ud(i,e,t,n,s,r){const o=t.x-e.x,a=t.y-e.y,c=t.z-e.z,l=Math.hypot(o,a,c);if(!(n>l+vi)){bx(i,e,t,r);return}const d=o*s.x+a*s.y+c*s.z,u=o-s.x*d,h=a-s.y*d,f=c-s.z*d,g=Math.hypot(u,h,f);if(!(g>ld)){sa(i,e,t,n,s,r);return}const _=1/g,m=u*_,p=h*_,E=f*_,S=Mx(g,d,n);if(!Number.isFinite(S)||!(S>vi)){sa(i,e,t,n,s,r);return}const y=Math.sqrt(Math.max(0,n*n-d*d));if(!(y>g+vi)){sa(i,e,t,n,s,r);return}const A=g*.5,T=Math.asinh(d/y),C=A/S,I=S*Math.cosh(C-T);for(let v=0;v<=r;v+=1){const b=v/r,P=g*b,N=S*Math.cosh((P-A)/S+T)-I,k=v*3;i[k]=e.x+m*P+s.x*N,i[k+1]=e.y+p*P+s.y*N,i[k+2]=e.z+E*P+s.z*N}i[0]=e.x,i[1]=e.y,i[2]=e.z;const x=r*3;i[x]=t.x,i[x+1]=t.y,i[x+2]=t.z}function Ex(){const i=new Zh,e=new ao(10,32,16),t=[],n=e.attributes.position,s=new Oe;for(let a=0;a<n.count;a+=1){const c=n.getY(a)/10;s.setScalar(Qn.lerp(.18,.75,Qn.smoothstep(c,-.6,.8))),t.push(s.r,s.g,s.b)}e.setAttribute("color",new dt(t,3)),i.add(new Et(e,new Si({vertexColors:!0,side:Bt})));const r=new Et(new ls(6,6),new Si({color:new Oe(5,5,5),side:ln}));r.position.set(0,7,2),r.lookAt(0,0,0),i.add(r);const o=new Et(new ls(3,4),new Si({color:new Oe(1.6,1.6,1.7),side:ln}));return o.position.set(-8,2,-3),o.lookAt(0,0,0),i.add(o),i}function Tx(i,e){i.onBeforeCompile=t=>{t.uniforms.uFadeRadius=e.uFadeRadius,t.uniforms.uBackdrop=e.uBackdrop,t.vertexShader=t.vertexShader.replace("#include <common>",`#include <common>
varying vec2 vFloorXY;`).replace("#include <worldpos_vertex>",`#include <worldpos_vertex>
vFloorXY = (modelMatrix * vec4(transformed, 1.0)).xy;`),t.fragmentShader=t.fragmentShader.replace("#include <common>",`#include <common>
varying vec2 vFloorXY;
uniform vec2 uFadeRadius;
uniform vec3 uBackdrop;`).replace("#include <dithering_fragment>",`float floorFade = smoothstep(uFadeRadius.x, uFadeRadius.y, length(vFloorXY));
gl_FragColor.rgb = mix(gl_FragColor.rgb, uBackdrop, floorFade);
#include <dithering_fragment>`)}}function Ax(i){const e=i.getContext(),t=e.getExtension("WEBGL_debug_renderer_info"),n=t?e.getParameter(t.UNMASKED_RENDERER_WEBGL):e.getParameter(e.RENDERER);return/swiftshader|llvmpipe|softpipe|software/i.test(String(n))}class Cx{constructor(e,t){this.scene=e,this.group=new yi,this.group.name="stage",e.add(this.group),t.toneMapping=Lh,e.background=new Oe,this.renderer=t,this._buildEnvironment(),this._onContextLost=()=>{this.environmentTarget=null},this._onContextRestored=()=>this._buildEnvironment(),t.domElement.addEventListener("webglcontextlost",this._onContextLost),t.domElement.addEventListener("webglcontextrestored",this._onContextRestored),e.environmentIntensity=.8,e.environmentRotation.set(Math.PI/2,0,0);const n=new Cg(16054010,9210502,.7);n.position.set(0,0,1),this.group.add(n);const s=new Pg(16775924,2);s.position.set(1.2,-2,6),this.group.add(s),this.fadeUniforms={uFadeRadius:{value:new Ge(3,6)},uBackdrop:{value:new Oe}},this.floorMaterial=new Si({toneMapped:!1,depthTest:!1,depthWrite:!1}),Tx(this.floorMaterial,this.fadeUniforms),this.floor=new Et(new kc(1,96),this.floorMaterial),this.floor.renderOrder=-1e3,this.floor.visible=!Ax(t),this.group.add(this.floor),this._layoutKey=""}_buildEnvironment(){var n;(n=this.environmentTarget)==null||n.dispose();const e=new _c(this.renderer),t=Ex();this.environmentTarget=e.fromScene(t,.02),t.traverse(s=>{var r,o;(r=s.geometry)==null||r.dispose(),(o=s.material)==null||o.dispose()}),e.dispose(),this.scene.environment=this.environmentTarget.texture}setColors(e,t){this.scene.background.set(e),this.fadeUniforms.uBackdrop.value.set(e).convertLinearToSRGB(),this.floorMaterial.color.set(t)}setLayout({reach:e,floorZ:t}){const n=`${e.toFixed(4)}|${t.toFixed(4)}`;if(n===this._layoutKey)return;this._layoutKey=n;const s=e*6;this.floor.scale.setScalar(s),this.floor.position.set(0,0,t),this.fadeUniforms.uFadeRadius.value.set(e*1.35,e*3.2)}dispose(){var e;this.scene.remove(this.group),this.group.traverse(t=>{var n,s;(s=(n=t.geometry)==null?void 0:n.dispose)==null||s.call(n),t.material&&t.material.dispose()}),this.renderer.domElement.removeEventListener("webglcontextlost",this._onContextLost),this.renderer.domElement.removeEventListener("webglcontextrestored",this._onContextRestored),(e=this.environmentTarget)==null||e.dispose(),this.scene.environment=null}}const wu=new bn,Cr=new B;class hd extends Lg{constructor(){super(),this.isLineSegmentsGeometry=!0,this.type="LineSegmentsGeometry";const e=[-1,2,0,1,2,0,-1,1,0,1,1,0,-1,0,0,1,0,0,-1,-1,0,1,-1,0],t=[-1,2,1,2,-1,1,1,1,-1,-1,1,-1,-1,-2,1,-2],n=[0,2,1,2,3,1,2,4,3,4,5,3,4,6,5,6,7,5];this.setIndex(n),this.setAttribute("position",new dt(e,3)),this.setAttribute("uv",new dt(t,2))}applyMatrix4(e){const t=this.attributes.instanceStart,n=this.attributes.instanceEnd;return t!==void 0&&(t.applyMatrix4(e),n.applyMatrix4(e),t.needsUpdate=!0),this.boundingBox!==null&&this.computeBoundingBox(),this.boundingSphere!==null&&this.computeBoundingSphere(),this}setPositions(e){let t;e instanceof Float32Array?t=e:Array.isArray(e)&&(t=new Float32Array(e));const n=new Gs(t,6,1);return this.setAttribute("instanceStart",new Wt(n,3,0)),this.setAttribute("instanceEnd",new Wt(n,3,3)),this.instanceCount=this.attributes.instanceStart.count,this.computeBoundingBox(),this.computeBoundingSphere(),this}setColors(e){let t;e instanceof Float32Array?t=e:Array.isArray(e)&&(t=new Float32Array(e));const n=new Gs(t,6,1);return this.setAttribute("instanceColorStart",new Wt(n,3,0)),this.setAttribute("instanceColorEnd",new Wt(n,3,3)),this}fromWireframeGeometry(e){return this.setPositions(e.attributes.position.array),this}fromEdgesGeometry(e){return this.setPositions(e.attributes.position.array),this}fromMesh(e){return this.fromWireframeGeometry(new Eg(e.geometry)),this}fromLineSegments(e){const t=e.geometry;return this.setPositions(t.attributes.position.array),this}computeBoundingBox(){this.boundingBox===null&&(this.boundingBox=new bn);const e=this.attributes.instanceStart,t=this.attributes.instanceEnd;e!==void 0&&t!==void 0&&(this.boundingBox.setFromBufferAttribute(e),wu.setFromBufferAttribute(t),this.boundingBox.union(wu))}computeBoundingSphere(){this.boundingSphere===null&&(this.boundingSphere=new On),this.boundingBox===null&&this.computeBoundingBox();const e=this.attributes.instanceStart,t=this.attributes.instanceEnd;if(e!==void 0&&t!==void 0){const n=this.boundingSphere.center;this.boundingBox.getCenter(n);let s=0;for(let r=0,o=e.count;r<o;r++)Cr.fromBufferAttribute(e,r),s=Math.max(s,n.distanceToSquared(Cr)),Cr.fromBufferAttribute(t,r),s=Math.max(s,n.distanceToSquared(Cr));this.boundingSphere.radius=Math.sqrt(s),isNaN(this.boundingSphere.radius)&&console.error("THREE.LineSegmentsGeometry.computeBoundingSphere(): Computed radius is NaN. The instanced position data is likely to have NaN values.",this)}}toJSON(){}}Me.line={worldUnits:{value:1},linewidth:{value:1},resolution:{value:new Ge(1,1)},dashOffset:{value:0},dashScale:{value:1},dashSize:{value:1},gapSize:{value:1}};Gt.line={uniforms:Oc.merge([Me.common,Me.fog,Me.line]),vertexShader:`
		#include <common>
		#include <color_pars_vertex>
		#include <fog_pars_vertex>
		#include <logdepthbuf_pars_vertex>
		#include <clipping_planes_pars_vertex>

		uniform float linewidth;
		uniform vec2 resolution;

		attribute vec3 instanceStart;
		attribute vec3 instanceEnd;

		attribute vec3 instanceColorStart;
		attribute vec3 instanceColorEnd;

		#ifdef WORLD_UNITS

			varying vec4 worldPos;
			varying vec3 worldStart;
			varying vec3 worldEnd;

			#ifdef USE_DASH

				varying vec2 vUv;

			#endif

		#else

			varying vec2 vUv;

		#endif

		#ifdef USE_DASH

			uniform float dashScale;
			attribute float instanceDistanceStart;
			attribute float instanceDistanceEnd;
			varying float vLineDistance;

		#endif

		void trimSegment( const in vec4 start, inout vec4 end ) {

			// trim end segment so it terminates between the camera plane and the near plane

			// conservative estimate of the near plane
			float a = projectionMatrix[ 2 ][ 2 ]; // 3nd entry in 3th column
			float b = projectionMatrix[ 3 ][ 2 ]; // 3nd entry in 4th column
			float nearEstimate = - 0.5 * b / a;

			float alpha = ( nearEstimate - start.z ) / ( end.z - start.z );

			end.xyz = mix( start.xyz, end.xyz, alpha );

		}

		void main() {

			#ifdef USE_COLOR

				vColor.xyz = ( position.y < 0.5 ) ? instanceColorStart : instanceColorEnd;

			#endif

			#ifdef USE_DASH

				vLineDistance = ( position.y < 0.5 ) ? dashScale * instanceDistanceStart : dashScale * instanceDistanceEnd;
				vUv = uv;

			#endif

			float aspect = resolution.x / resolution.y;

			// camera space
			vec4 start = modelViewMatrix * vec4( instanceStart, 1.0 );
			vec4 end = modelViewMatrix * vec4( instanceEnd, 1.0 );

			#ifdef WORLD_UNITS

				worldStart = start.xyz;
				worldEnd = end.xyz;

			#else

				vUv = uv;

			#endif

			// special case for perspective projection, and segments that terminate either in, or behind, the camera plane
			// clearly the gpu firmware has a way of addressing this issue when projecting into ndc space
			// but we need to perform ndc-space calculations in the shader, so we must address this issue directly
			// perhaps there is a more elegant solution -- WestLangley

			bool perspective = ( projectionMatrix[ 2 ][ 3 ] == - 1.0 ); // 4th entry in the 3rd column

			if ( perspective ) {

				if ( start.z < 0.0 && end.z >= 0.0 ) {

					trimSegment( start, end );

				} else if ( end.z < 0.0 && start.z >= 0.0 ) {

					trimSegment( end, start );

				}

			}

			// clip space
			vec4 clipStart = projectionMatrix * start;
			vec4 clipEnd = projectionMatrix * end;

			// ndc space
			vec3 ndcStart = clipStart.xyz / clipStart.w;
			vec3 ndcEnd = clipEnd.xyz / clipEnd.w;

			// direction
			vec2 dir = ndcEnd.xy - ndcStart.xy;

			// account for clip-space aspect ratio
			dir.x *= aspect;
			dir = normalize( dir );

			#ifdef WORLD_UNITS

				vec3 worldDir = normalize( end.xyz - start.xyz );
				vec3 tmpFwd = normalize( mix( start.xyz, end.xyz, 0.5 ) );
				vec3 worldUp = normalize( cross( worldDir, tmpFwd ) );
				vec3 worldFwd = cross( worldDir, worldUp );
				worldPos = position.y < 0.5 ? start: end;

				// height offset
				float hw = linewidth * 0.5;
				worldPos.xyz += position.x < 0.0 ? hw * worldUp : - hw * worldUp;

				// don't extend the line if we're rendering dashes because we
				// won't be rendering the endcaps
				#ifndef USE_DASH

					// cap extension
					worldPos.xyz += position.y < 0.5 ? - hw * worldDir : hw * worldDir;

					// add width to the box
					worldPos.xyz += worldFwd * hw;

					// endcaps
					if ( position.y > 1.0 || position.y < 0.0 ) {

						worldPos.xyz -= worldFwd * 2.0 * hw;

					}

				#endif

				// project the worldpos
				vec4 clip = projectionMatrix * worldPos;

				// shift the depth of the projected points so the line
				// segments overlap neatly
				vec3 clipPose = ( position.y < 0.5 ) ? ndcStart : ndcEnd;
				clip.z = clipPose.z * clip.w;

			#else

				vec2 offset = vec2( dir.y, - dir.x );
				// undo aspect ratio adjustment
				dir.x /= aspect;
				offset.x /= aspect;

				// sign flip
				if ( position.x < 0.0 ) offset *= - 1.0;

				// endcaps
				if ( position.y < 0.0 ) {

					offset += - dir;

				} else if ( position.y > 1.0 ) {

					offset += dir;

				}

				// adjust for linewidth
				offset *= linewidth;

				// adjust for clip-space to screen-space conversion // maybe resolution should be based on viewport ...
				offset /= resolution.y;

				// select end
				vec4 clip = ( position.y < 0.5 ) ? clipStart : clipEnd;

				// back to clip space
				offset *= clip.w;

				clip.xy += offset;

			#endif

			gl_Position = clip;

			vec4 mvPosition = ( position.y < 0.5 ) ? start : end; // this is an approximation

			#include <logdepthbuf_vertex>
			#include <clipping_planes_vertex>
			#include <fog_vertex>

		}
		`,fragmentShader:`
		uniform vec3 diffuse;
		uniform float opacity;
		uniform float linewidth;

		#ifdef USE_DASH

			uniform float dashOffset;
			uniform float dashSize;
			uniform float gapSize;

		#endif

		varying float vLineDistance;

		#ifdef WORLD_UNITS

			varying vec4 worldPos;
			varying vec3 worldStart;
			varying vec3 worldEnd;

			#ifdef USE_DASH

				varying vec2 vUv;

			#endif

		#else

			varying vec2 vUv;

		#endif

		#include <common>
		#include <color_pars_fragment>
		#include <fog_pars_fragment>
		#include <logdepthbuf_pars_fragment>
		#include <clipping_planes_pars_fragment>

		vec2 closestLineToLine(vec3 p1, vec3 p2, vec3 p3, vec3 p4) {

			float mua;
			float mub;

			vec3 p13 = p1 - p3;
			vec3 p43 = p4 - p3;

			vec3 p21 = p2 - p1;

			float d1343 = dot( p13, p43 );
			float d4321 = dot( p43, p21 );
			float d1321 = dot( p13, p21 );
			float d4343 = dot( p43, p43 );
			float d2121 = dot( p21, p21 );

			float denom = d2121 * d4343 - d4321 * d4321;

			float numer = d1343 * d4321 - d1321 * d4343;

			mua = numer / denom;
			mua = clamp( mua, 0.0, 1.0 );
			mub = ( d1343 + d4321 * ( mua ) ) / d4343;
			mub = clamp( mub, 0.0, 1.0 );

			return vec2( mua, mub );

		}

		void main() {

			float alpha = opacity;
			vec4 diffuseColor = vec4( diffuse, alpha );

			#include <clipping_planes_fragment>

			#ifdef USE_DASH

				if ( vUv.y < - 1.0 || vUv.y > 1.0 ) discard; // discard endcaps

				if ( mod( vLineDistance + dashOffset, dashSize + gapSize ) > dashSize ) discard; // todo - FIX

			#endif

			#ifdef WORLD_UNITS

				// Find the closest points on the view ray and the line segment
				vec3 rayEnd = normalize( worldPos.xyz ) * 1e5;
				vec3 lineDir = worldEnd - worldStart;
				vec2 params = closestLineToLine( worldStart, worldEnd, vec3( 0.0, 0.0, 0.0 ), rayEnd );

				vec3 p1 = worldStart + lineDir * params.x;
				vec3 p2 = rayEnd * params.y;
				vec3 delta = p1 - p2;
				float len = length( delta );
				float norm = len / linewidth;

				#ifndef USE_DASH

					#ifdef USE_ALPHA_TO_COVERAGE

						float dnorm = fwidth( norm );
						alpha = 1.0 - smoothstep( 0.5 - dnorm, 0.5 + dnorm, norm );

					#else

						if ( norm > 0.5 ) {

							discard;

						}

					#endif

				#endif

			#else

				#ifdef USE_ALPHA_TO_COVERAGE

					// artifacts appear on some hardware if a derivative is taken within a conditional
					float a = vUv.x;
					float b = ( vUv.y > 0.0 ) ? vUv.y - 1.0 : vUv.y + 1.0;
					float len2 = a * a + b * b;
					float dlen = fwidth( len2 );

					if ( abs( vUv.y ) > 1.0 ) {

						alpha = 1.0 - smoothstep( 1.0 - dlen, 1.0 + dlen, len2 );

					}

				#else

					if ( abs( vUv.y ) > 1.0 ) {

						float a = vUv.x;
						float b = ( vUv.y > 0.0 ) ? vUv.y - 1.0 : vUv.y + 1.0;
						float len2 = a * a + b * b;

						if ( len2 > 1.0 ) discard;

					}

				#endif

			#endif

			#include <logdepthbuf_fragment>
			#include <color_fragment>

			gl_FragColor = vec4( diffuseColor.rgb, alpha );

			#include <tonemapping_fragment>
			#include <colorspace_fragment>
			#include <fog_fragment>
			#include <premultiplied_alpha_fragment>

		}
		`};class dd extends Mn{constructor(e){super({type:"LineMaterial",uniforms:Oc.clone(Gt.line.uniforms),vertexShader:Gt.line.vertexShader,fragmentShader:Gt.line.fragmentShader,clipping:!0}),this.isLineMaterial=!0,this.setValues(e)}get color(){return this.uniforms.diffuse.value}set color(e){this.uniforms.diffuse.value=e}get worldUnits(){return"WORLD_UNITS"in this.defines}set worldUnits(e){e===!0?this.defines.WORLD_UNITS="":delete this.defines.WORLD_UNITS}get linewidth(){return this.uniforms.linewidth.value}set linewidth(e){this.uniforms.linewidth&&(this.uniforms.linewidth.value=e)}get dashed(){return"USE_DASH"in this.defines}set dashed(e){e===!0!==this.dashed&&(this.needsUpdate=!0),e===!0?this.defines.USE_DASH="":delete this.defines.USE_DASH}get dashScale(){return this.uniforms.dashScale.value}set dashScale(e){this.uniforms.dashScale.value=e}get dashSize(){return this.uniforms.dashSize.value}set dashSize(e){this.uniforms.dashSize.value=e}get dashOffset(){return this.uniforms.dashOffset.value}set dashOffset(e){this.uniforms.dashOffset.value=e}get gapSize(){return this.uniforms.gapSize.value}set gapSize(e){this.uniforms.gapSize.value=e}get opacity(){return this.uniforms.opacity.value}set opacity(e){this.uniforms&&(this.uniforms.opacity.value=e)}get resolution(){return this.uniforms.resolution.value}set resolution(e){this.uniforms.resolution.value.copy(e)}get alphaToCoverage(){return"USE_ALPHA_TO_COVERAGE"in this.defines}set alphaToCoverage(e){this.defines&&(e===!0!==this.alphaToCoverage&&(this.needsUpdate=!0),e===!0?this.defines.USE_ALPHA_TO_COVERAGE="":delete this.defines.USE_ALPHA_TO_COVERAGE)}}const ra=new lt,Pu=new B,Lu=new B,At=new lt,Ct=new lt,dn=new lt,oa=new B,aa=new nt,Rt=new Ng,Iu=new B,Rr=new bn,wr=new On,fn=new lt;let pn,Mi;function Du(i,e,t){return fn.set(0,0,-e,1).applyMatrix4(i.projectionMatrix),fn.multiplyScalar(1/fn.w),fn.x=Mi/t.width,fn.y=Mi/t.height,fn.applyMatrix4(i.projectionMatrixInverse),fn.multiplyScalar(1/fn.w),Math.abs(Math.max(fn.x,fn.y))}function Rx(i,e){const t=i.matrixWorld,n=i.geometry,s=n.attributes.instanceStart,r=n.attributes.instanceEnd,o=Math.min(n.instanceCount,s.count);for(let a=0,c=o;a<c;a++){Rt.start.fromBufferAttribute(s,a),Rt.end.fromBufferAttribute(r,a),Rt.applyMatrix4(t);const l=new B,d=new B;pn.distanceSqToSegment(Rt.start,Rt.end,d,l),d.distanceTo(l)<Mi*.5&&e.push({point:d,pointOnLine:l,distance:pn.origin.distanceTo(d),object:i,face:null,faceIndex:a,uv:null,uv1:null})}}function wx(i,e,t){const n=e.projectionMatrix,r=i.material.resolution,o=i.matrixWorld,a=i.geometry,c=a.attributes.instanceStart,l=a.attributes.instanceEnd,d=Math.min(a.instanceCount,c.count),u=-e.near;pn.at(1,dn),dn.w=1,dn.applyMatrix4(e.matrixWorldInverse),dn.applyMatrix4(n),dn.multiplyScalar(1/dn.w),dn.x*=r.x/2,dn.y*=r.y/2,dn.z=0,oa.copy(dn),aa.multiplyMatrices(e.matrixWorldInverse,o);for(let h=0,f=d;h<f;h++){if(At.fromBufferAttribute(c,h),Ct.fromBufferAttribute(l,h),At.w=1,Ct.w=1,At.applyMatrix4(aa),Ct.applyMatrix4(aa),At.z>u&&Ct.z>u)continue;if(At.z>u){const S=At.z-Ct.z,y=(At.z-u)/S;At.lerp(Ct,y)}else if(Ct.z>u){const S=Ct.z-At.z,y=(Ct.z-u)/S;Ct.lerp(At,y)}At.applyMatrix4(n),Ct.applyMatrix4(n),At.multiplyScalar(1/At.w),Ct.multiplyScalar(1/Ct.w),At.x*=r.x/2,At.y*=r.y/2,Ct.x*=r.x/2,Ct.y*=r.y/2,Rt.start.copy(At),Rt.start.z=0,Rt.end.copy(Ct),Rt.end.z=0;const _=Rt.closestPointToPointParameter(oa,!0);Rt.at(_,Iu);const m=Qn.lerp(At.z,Ct.z,_),p=m>=-1&&m<=1,E=oa.distanceTo(Iu)<Mi*.5;if(p&&E){Rt.start.fromBufferAttribute(c,h),Rt.end.fromBufferAttribute(l,h),Rt.start.applyMatrix4(o),Rt.end.applyMatrix4(o);const S=new B,y=new B;pn.distanceSqToSegment(Rt.start,Rt.end,y,S),t.push({point:y,pointOnLine:S,distance:pn.origin.distanceTo(y),object:i,face:null,faceIndex:h,uv:null,uv1:null})}}}class Px extends Et{constructor(e=new hd,t=new dd({color:Math.random()*16777215})){super(e,t),this.isLineSegments2=!0,this.type="LineSegments2"}computeLineDistances(){const e=this.geometry,t=e.attributes.instanceStart,n=e.attributes.instanceEnd,s=new Float32Array(2*t.count);for(let o=0,a=0,c=t.count;o<c;o++,a+=2)Pu.fromBufferAttribute(t,o),Lu.fromBufferAttribute(n,o),s[a]=a===0?0:s[a-1],s[a+1]=s[a]+Pu.distanceTo(Lu);const r=new Gs(s,2,1);return e.setAttribute("instanceDistanceStart",new Wt(r,1,0)),e.setAttribute("instanceDistanceEnd",new Wt(r,1,1)),this}raycast(e,t){const n=this.material.worldUnits,s=e.camera;s===null&&!n&&console.error('LineSegments2: "Raycaster.camera" needs to be set in order to raycast against LineSegments2 while worldUnits is set to false.');const r=e.params.Line2!==void 0&&e.params.Line2.threshold||0;pn=e.ray;const o=this.matrixWorld,a=this.geometry,c=this.material;Mi=c.linewidth+r,a.boundingSphere===null&&a.computeBoundingSphere(),wr.copy(a.boundingSphere).applyMatrix4(o);let l;if(n)l=Mi*.5;else{const u=Math.max(s.near,wr.distanceToPoint(pn.origin));l=Du(s,u,c.resolution)}if(wr.radius+=l,pn.intersectsSphere(wr)===!1)return;a.boundingBox===null&&a.computeBoundingBox(),Rr.copy(a.boundingBox).applyMatrix4(o);let d;if(n)d=Mi*.5;else{const u=Math.max(s.near,Rr.distanceToPoint(pn.origin));d=Du(s,u,c.resolution)}Rr.expandByScalar(d),pn.intersectsBox(Rr)!==!1&&(n?Rx(this,t):wx(this,s,t))}onBeforeRender(e){const t=this.material.uniforms;t&&t.resolution&&(e.getViewport(ra),this.material.uniforms.resolution.value.set(ra.z,ra.w))}}class Lx{constructor(e,{linewidth:t}){this.parent=e,this.material=new dd({linewidth:t,vertexColors:!0,worldUnits:!1}),this.object=new Px(void 0,this.material),this.object.frustumCulled=!1,this.object.renderOrder=870,e.add(this.object),this.count=0,this.capacity=0,this._color=new Oe,this._allocate(4096)}_allocate(e){const t=new Float32Array(e*6),n=new Float32Array(e*6);this.positions&&(t.set(this.positions),n.set(this.colors)),this.positions=t,this.colors=n,this.capacity=e,this._replaceGeometry();const s=new Gs(t,6,1);s.setUsage(as),this.geometry.setAttribute("instanceStart",new Wt(s,3,0)),this.geometry.setAttribute("instanceEnd",new Wt(s,3,3));const r=new Gs(n,6,1);r.setUsage(as),this.geometry.setAttribute("instanceColorStart",new Wt(r,3,0)),this.geometry.setAttribute("instanceColorEnd",new Wt(r,3,3)),this.positionBuffer=s,this.colorBuffer=r}_replaceGeometry(){const e=this.geometry;this.geometry=new hd,this.object.geometry=this.geometry,e==null||e.dispose()}setResolution(e,t){this.material.resolution.set(e,t)}begin(){this.count=0}addPolyline(e,t,n){const s=t-1;if(s<1)return;if(this.count+s>this.capacity){let d=this.capacity;for(;this.count+s>d;)d*=2;this._allocate(d)}this._color.set(n);const{r,g:o,b:a}=this._color,c=this.positions,l=this.colors;for(let d=0;d<s;d+=1){const u=(this.count+d)*6,h=d*3;c[u]=e[h],c[u+1]=e[h+1],c[u+2]=e[h+2],c[u+3]=e[h+3],c[u+4]=e[h+4],c[u+5]=e[h+5],l[u]=r,l[u+1]=o,l[u+2]=a,l[u+3]=r,l[u+4]=o,l[u+5]=a}this.count+=s}end(){this.geometry.instanceCount=this.count,this.positionBuffer.addUpdateRange(0,this.count*6),this.positionBuffer.needsUpdate=!0,this.colorBuffer.addUpdateRange(0,this.count*6),this.colorBuffer.needsUpdate=!0}dispose(){this.parent.remove(this.object),this.geometry.dispose(),this.material.dispose()}}const Ix=.004,Nu=.0028,Uu=8e-4,Fu=.0045,Ou=.0012,Dx=new B(0,1,0),Nx=new B(0,0,1);class ca{constructor(e,t,n,{colored:s=!1}={}){this.parent=e,this.geometry=t,this.material=n,this.colored=s,this.count=0,this.capacity=0,this.mesh=null,this._allocate(32)}_allocate(e){const t=this.mesh,n=new xg(this.geometry,this.material,e);n.instanceMatrix.setUsage(as),this.colored&&(n.instanceColor=new pc(new Float32Array(e*3),3),n.instanceColor.setUsage(as)),n.frustumCulled=!1,n.count=0,t&&(n.instanceMatrix.array.set(t.instanceMatrix.array),this.colored&&n.instanceColor.array.set(t.instanceColor.array),this.parent.remove(t),t.dispose()),this.parent.add(n),this.mesh=n,this.capacity=e}begin(){this.count=0}add(e,t=null){this.count>=this.capacity&&this._allocate(this.capacity*2),this.mesh.setMatrixAt(this.count,e),t&&this.mesh.setColorAt(this.count,t),this.count+=1}end(){this.mesh.count=this.count,this.mesh.instanceMatrix.needsUpdate=!0,this.colored&&(this.mesh.instanceColor.needsUpdate=!0)}dispose(){this.parent.remove(this.mesh),this.mesh.dispose()}}class Ux{constructor(e,{collectEdges:t}){this.collectEdges=t,this.group=new yi,this.group.name="machine-details",e.add(this.group),this.materials={frame:new Qr({color:16777215,roughness:.42,metalness:.8}),eyelet:new Qr({color:14672614,roughness:.22,metalness:1})},this.geometries={cylinder:new oo(1,1,1,12,1,!1),eyelet:new Jr(Nu,Uu,8,24),anchorEyelet:new Jr(Fu,Ou,8,24)},this.pools={frame:new ca(this.group,this.geometries.cylinder,this.materials.frame,{colored:!0}),eyelet:new ca(this.group,this.geometries.eyelet,this.materials.eyelet),anchorEyelet:new ca(this.group,this.geometries.anchorEyelet,this.materials.eyelet)},this._matrix=new nt,this._quaternion=new ni,this._position=new B,this._scale=new B,this._a=new B,this._b=new B,this._d=new B,this._color=new Oe,this._tint=new Oe,this.theme=null,this._lineDirections=new Map,this._eyeletOrientations=new Map,this._handled=new Set}handles(e){return this._handled.has(e)}update(e){for(const t of Object.values(this.pools))t.begin();this._handled.clear(),this._addFrames(e),this._addEyelets(e);for(const t of Object.values(this.pools))t.end()}_collectLineDirections(e){const t=this._lineDirections;for(const n of t.values())n.set(0,0,0);for(const n of e.query([Vt])){const s=e.getComponent(n,Vt),r=s.attachmentPointA_world,o=s.attachmentPointB_world;if(this._d.set(o.x-r.x,o.y-r.y,o.z-r.z),!(this._d.lengthSq()<1e-12)){this._d.normalize();for(const a of[s.entityA,s.entityB]){let c=t.get(a);c||(c=new B,t.set(a,c)),c.add(c.dot(this._d)<0?this._d.clone().negate():this._d)}}}}_span(e,t,n,s,r=null){this._d.subVectors(n,t);const o=this._d.length();o<1e-6||(this._quaternion.setFromUnitVectors(Dx,this._d.divideScalar(o)),this._position.addVectors(t,n).multiplyScalar(.5),this._scale.set(s,o,s),this._matrix.compose(this._position,this._quaternion,this._scale),e.add(this._matrix,r))}setTheme(e){this.theme=e,this.materials.eyelet.color.set(e.eyelet);const t=e.label==="High Contrast";Object.assign(this.materials.frame,{roughness:t?.85:.42,metalness:t?0:.8}),Object.assign(this.materials.eyelet,{roughness:t?.85:.22,metalness:t?0:1})}_frameColor(e,t){var r;const n=(r=e.getComponent(t,Ot))==null?void 0:r.color,s=typeof n=="string"&&n.length>0;return this.theme.frame===null?this._color.set(s?n:"#c4c8ce"):(this._color.set(this.theme.frame),s&&this._color.lerp(this._tint.set(n),this.theme.frameTint),this._color)}_addFrames(e){for(const t of[Ns])for(const n of e.query([t])){const s=e.getComponent(n,t),r=Array.isArray(s==null?void 0:s.members)?s.members:[],o=r.map(c=>{var l;return((l=e.getComponent(c,st))==null?void 0:l.pos)??null}),a=this._frameColor(e,n);for(const[c,l]of this.collectEdges(r.length,s==null?void 0:s.renderSegments)){if(!o[c]||!o[l])continue;const d=this._a.copy(o[c]),u=this._b.copy(o[l]);this._trimAtEyelet(e,r[c],d,u),this._trimAtEyelet(e,r[l],u,d),this._span(this.pools.frame,d,u,Ix,a)}}}_trimAtEyelet(e,t,n,s){if(!this._isEyelet(e,t))return;const o=e.getComponent(t,$t).tags.includes("Anchor")?Fu+Ou:Nu+Uu;this._d.subVectors(s,n);const a=this._d.length();a>o*2&&n.addScaledVector(this._d,o/a)}reset(){this._eyeletOrientations.clear()}_isEyelet(e,t){var s;const n=((s=e.getComponent(t,$t))==null?void 0:s.tags)??[];return n.includes("Anchor")||n.includes("Pinhole")||n.includes("Eyelet")}_addEyelets(e){let t=!1;for(const n of e.query([$t,st])){if(!this._isEyelet(e,n))continue;const s=e.getComponent(n,$t).tags.includes("Anchor");this._handled.add(n);const r=e.getComponent(n,st).pos;let o=this._eyeletOrientations.get(n);if(!o){t||(this._collectLineDirections(e),t=!0),o=new ni;const a=this._lineDirections.get(n);a&&a.lengthSq()>1e-12&&(o.setFromUnitVectors(Nx,this._d.copy(a).normalize()),this._eyeletOrientations.set(n,o))}this._quaternion.copy(o),this._position.set(r.x,r.y,r.z),this._matrix.compose(this._position,this._quaternion,this._scale.setScalar(1)),(s?this.pools.anchorEyelet:this.pools.eyelet).add(this._matrix)}}dispose(){var e;for(const t of Object.values(this.pools))t.dispose();for(const t of Object.values(this.geometries))t.dispose();for(const t of Object.values(this.materials))t.dispose();(e=this.group.parent)==null||e.remove(this.group)}}const wt=1e-9,vc=48,Fx=24,Ox=1.6,qi=2.5,la="#ffd34d",Bx=new $e(0,0,1),fd="#2a3542",kx="#ff3b30",Bu=.002,zx=.024,Hc=.055,Gc=.0204,pd=48,xc=18,Hx=10,Gx="#ffd34d",Vx=.004,Wx=8,Xx=10,qx=0,Yx=.18,$x=.08,jx=.02,Zx="#dda46b",ku="#79b1e0",zu="#ffffff",Hu="#76c5bb",Kx="#ffd34d",ua=3,Jx=8e-4,Qx=3,Ln=0,cn=.005,Gu=163.8,Vu=32,eS=14,tS=12,nS=.0012,iS=18,sS=-Math.PI*.25,rS=1.05,oS=1e-4,aS=.004,Wu=new B(0,1,0),md={force:{width:140.8,height:52,pad:4,radius:12,lineWidth:5,textY:.52,fill:"rgba(12, 17, 31, 1.0)",stroke:"rgba(255, 211, 77, 0.96)",textColor:"#f7fbff",font:'600 36px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif'},trace:{width:332.8,height:64,pad:3,radius:10,lineWidth:3,textY:.53,fill:"rgba(12, 17, 31, 0.92)",stroke:"rgba(56, 189, 248, 0.95)",textColor:"#62d5ff",font:'600 24px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif'},preview:{width:332.8,height:64,pad:3,radius:10,lineWidth:3,textY:.53,fill:"rgba(18, 38, 52, 0.86)",stroke:"rgba(45, 212, 191, 0.82)",textColor:"#bff8f2",font:'600 24px system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif'}},et=(i,e)=>Number.isFinite(i)?i:e,jn=i=>!!(i&&Number.isFinite(i.x)&&Number.isFinite(i.y)&&Number.isFinite(i.z)),Xu=(i,e)=>i.x*e.x+i.y*e.y+i.z*e.z,Pr=(i,e)=>{for(const t of i)t&&(t.visible=e)};function cS(i){var t;const e=(t=i==null?void 0:i.getResource)==null?void 0:t.call(i,"gravity");return jn(e)&&e.lengthSq()>wt?e.clone().normalize().scale(-1):new $e(0,0,1)}function ha(i,e,t){var s;const n=i.getComponent(e,In);if(n!=null&&n.cablePlaneNormalLocal){const r=n.cablePlaneNormalLocal.clone(),o=(s=i.getComponent(e,ns))==null?void 0:s.quaternion;if(o!=null&&o.transformVector){const a=o.transformVector(r);if(a.lengthSq()>wt)return a.normalize()}if(r.lengthSq()>wt)return r.normalize()}return n!=null&&n.cablePlaneNormal&&n.cablePlaneNormal.lengthSq()>wt?n.cablePlaneNormal.clone().normalize():t.clone().normalize()}function Gr(i,e,t){const n=i.clone().subtract(e);return Math.atan2(n.dot(t.v),n.dot(t.u))}function lS(i,e,t,n,s,r,o,a,c,l){var E;if(!s||!Number.isFinite(r)||r<=wt||!o)return;const d=Math.max(0,ih(i,t,n));if(!(d>wt))return;const u=Gr(o,s,a),h=!!((E=t==null?void 0:t.cw)!=null&&E[n]),f=2*Math.PI-1e-4;if(!l){const S=Math.min(d/r,f);e.push({center:s,radius:r,basis:a,startAngle:u,endAngle:h?u-S:u+S,cw:h,color:c});return}const g=Number.isFinite(t==null?void 0:t.cableHalfWidth)?Math.max(0,t.cableHalfWidth):0,_=r+g;if(!(_>wt))return;const m=2*g;let p=d;for(let S=0;p>wt&&S<128;S+=1){const y=_+m*S,A=2*Math.PI*y,T=Math.min(p,A);if(!(T>wt))break;const C=T>=A-1e-6?2*Math.PI:Math.min(T/y,f);if(e.push({center:s,radius:y,basis:a,startAngle:u,endAngle:h?u-C:u+C,cw:h,color:c}),p-=T,!(m>wt))break}}function uS(i,e,t,n,s,r,o){const a=Math.PI*2;let c=r;if(o)for(;c>s;)c-=a;else for(;c<s;)c+=a;const l=c-s,d=Math.min(vc,Math.max(2,Math.ceil(Math.abs(l)/a*vc)));for(let u=0;u<=d;u+=1){const h=s+l*(u/d),f=Math.cos(h),g=Math.sin(h),_=u*3;i[_]=e.x+n.u.x*t*f+n.v.x*t*g,i[_+1]=e.y+n.u.y*t*f+n.v.y*t*g,i[_+2]=e.z+n.u.z*t*f+n.v.z*t*g}return d+1}function hS(i,e,t=fd){const n=i.clone(),s=n.attributes.position,r=new Float32Array(s.count*3),o=new Oe(e),a=new Oe(t);for(let c=0;c<s.count;c+=1){const l=s.getX(c)>=0?o:a;r[c*3]=l.r,r[c*3+1]=l.g,r[c*3+2]=l.b}return n.setAttribute("color",new gt(r,3)),n}function Ts(i){i&&i.traverse(e=>{if(e.geometry&&e.userData.ownsGeometry&&e.geometry.dispose(),e.material&&e.userData.ownsMaterial){const t=Array.isArray(e.material)?e.material:[e.material];for(const n of t)n.map&&e.userData.ownsTexture&&n.map.dispose(),n.dispose()}})}function dS(i){const e=Number.isFinite(i)?Math.max(0,i):0;return e>=1e3?`${(e/1e3).toFixed(1)} kN`:e>=100?`${e.toFixed(0)} N`:e>=10?`${e.toFixed(1)} N`:`${e.toFixed(2)} N`}function fS(i){const e=Number.isFinite(i==null?void 0:i.constraintForceMagnitude)?Math.max(0,i.constraintForceMagnitude):0,t=Number.isFinite(i==null?void 0:i.transferredConstraintForceMagnitude)?Math.max(0,i.transferredConstraintForceMagnitude):0;return Math.max(e,t)}function gd(i,e,t){const{width:n,height:s,pad:r,radius:o,lineWidth:a,fill:c,stroke:l,textColor:d,font:u,textY:h}=e;i.clearRect(0,0,n,s),i.fillStyle=c,i.strokeStyle=l,i.lineWidth=a,i.beginPath(),typeof i.roundRect=="function"?i.roundRect(r,r,n-r*2,s-r*2,o):i.rect(r,r,n-r*2,s-r*2),i.fill(),i.stroke(),i.fillStyle=d,i.font=u,i.textAlign="center",i.textBaseline="middle",i.fillText(t,n*.5,s*h)}function da(i,e,{renderOrder:t,opacity:n=1,sizeAttenuation:s=!0,fallbackColor:r=16777215}={}){const o=md[i];let a=null;if(typeof document<"u"&&typeof document.createElement=="function"){const l=document.createElement("canvas");l.width=o.width,l.height=o.height;const d=l.getContext("2d");d&&(gd(d,o,e),a=new bg(l),a.colorSpace=Ht,a.needsUpdate=!0)}const c=new _g(new Jh({map:a,color:a?16777215:r,transparent:!0,opacity:n,depthTest:!1,depthWrite:!1,sizeAttenuation:s,toneMapped:!1}));return c.renderOrder=t,c.frustumCulled=!1,c.userData={ownsMaterial:!0,ownsTexture:!!a,text:e,styleKey:i},c}function fa(i,e,t=(n=>(n=i==null?void 0:i.userData)==null?void 0:n.styleKey)()){var o,a,c;if(!i||i.userData.text===e&&i.userData.styleKey===t)return;i.userData.text=e,i.userData.styleKey=t;const s=(o=i.material)==null?void 0:o.map,r=(c=(a=s==null?void 0:s.image)==null?void 0:a.getContext)==null?void 0:c.call(a,"2d");r&&(gd(r,md[t],e),s.needsUpdate=!0)}function eo(i,e,t){if(!i||!e||!Number.isFinite(t)||t<=0)return null;if(i.isPerspectiveCamera&&Number.isFinite(i.fov)){const n=new B;i.getWorldDirection(n);const s=e.clone().sub(i.position).dot(n);return s>wt?2*s*Math.tan(Qn.degToRad(i.fov)*.5)/t:null}if(i.isOrthographicCamera&&Number.isFinite(i.top)&&Number.isFinite(i.bottom)){const n=Number.isFinite(i.zoom)&&i.zoom>wt?i.zoom:1;return(i.top-i.bottom)/n/t}return null}function pS(i,e){if(!(i!=null&&i.isPerspectiveCamera)||!Number.isFinite(i.fov)||!Number.isFinite(e)||e<=0)return{width:Hc,height:Gc};const t=2/(e/Math.tan(Qn.degToRad(i.fov)*.5));return{width:pd*t,height:xc*t}}function mS(i,e,t){var o,a,c;const n=new B(1,0,0),s=new B(0,1,0);if(e!=null&&e.quaternion)n.applyQuaternion(e.quaternion).normalize(),s.applyQuaternion(e.quaternion).normalize();else if(jn((o=i==null?void 0:i[0])==null?void 0:o.upDirection)){const l=i[0].upDirection;s.set(l.x,l.y,l.z).normalize()}const r=[];for(const l of i??[]){const d=(a=l==null?void 0:l.joint)==null?void 0:a.attachmentPointA_world,u=(c=l==null?void 0:l.joint)==null?void 0:c.attachmentPointB_world,h=jn(d)&&jn(u)?new B((d.x+u.x)*.5,(d.y+u.y)*.5,(d.z+u.z)*.5):null;if(l.jointPosition=h,!h||!jn(l.upDirection)){l.position=null;continue}const f=eo(e,h,t),g=f?(xc*.5+Hx)*f:zx,_=h.clone().add(new B(l.upDirection.x*g,l.upDirection.y*g,l.upDirection.z*g));if(l.position=_,i.length<2)continue;const m=eo(e,_,t),p=Xu(_,n),E=Xu(_,s);r.push({spec:l,anchor:_,baseX:p,baseY:E,x:p,y:E,halfWidth:m?pd*.5*m:Hc*.5,halfHeight:m?xc*.5*m:Gc*.5,margin:m?Wx*m:Vx})}for(let l=0;l<Xx&&r.length>=2;l+=1){let d=!1;for(let u=0;u<r.length;u+=1)for(let h=u+1;h<r.length;h+=1){const f=r[u],g=r[h],_=g.x-f.x,m=g.y-f.y,p=Math.max(f.margin,g.margin),E=f.halfWidth+g.halfWidth+p-Math.abs(_),S=f.halfHeight+g.halfHeight+p-Math.abs(m);if(E>0&&S>0)if(d=!0,E<S){const y=E*.5*(_===0?u%2===0?1:-1:Math.sign(_));f.x-=y,g.x+=y}else{const y=S*.5*(m===0?u%2===0?1:-1:Math.sign(m));f.y-=y,g.y+=y}}if(!d)break}for(const l of r)l.spec.position=l.anchor.clone().addScaledVector(n,l.x-l.baseX).addScaledVector(s,l.y-l.baseY)}function gS(i,e){if(!Number.isInteger(i)||i<2)return[];const t=[],n=new Set,s=(r,o)=>{if(!Number.isInteger(r)||!Number.isInteger(o)||r<0||o<0||r>=i||o>=i||r===o)return;const a=r<o?`${r}:${o}`:`${o}:${r}`;n.has(a)||(n.add(a),t.push([r,o]))};if(Array.isArray(e)&&e.length>0){for(const r of e)if(!(!Array.isArray(r)||r.length<2)){for(let o=0;o<r.length-1;o+=1)s(r[o],r[o+1]);r.length>2&&r[0]!==r[r.length-1]&&s(r[r.length-1],r[0])}return t}for(let r=0;r<i;r+=1)for(let o=r+1;o<i;o+=1)s(r,o);return t}class pa{constructor(e,t={}){fo(this,"runInPause",!0);this.canvas=e,this.options=t,this.defaultPlaneNormal=t.planeNormal?t.planeNormal.clone().normalize():Bx.clone(),this.scene=new Zh,this.renderer=new _x({canvas:e,antialias:t.antialias??!0,powerPreference:"high-performance"});const n=typeof navigator<"u"&&navigator.userAgent||"",s=typeof window<"u"&&window.devicePixelRatio||1;this.renderer.setPixelRatio(Math.min(s,/Android|iPhone|iPad|iPod/i.test(n)?1.5:2)),this.renderer.outputColorSpace=Ht;const r=Math.max(1,e.clientWidth||e.width||1),o=Math.max(1,e.clientHeight||e.height||1);this.renderer.setSize(r,o,!1),this.camera=new Qt(48,r/o,1e-4,30);const a=et(t.targetX,0),c=et(t.targetY,0),l=et(t.cameraZ,2.2);this.camera.position.set(a,c+.04,l),this.camera.up.set(0,0,1),this.camera.lookAt(a,c,0),this._baseViewTarget=new B(a,c,0),this._baseCameraDistance=Math.max(.001,et(t.cameraDistance,this.camera.position.clone().sub(this._baseViewTarget).length())),this.viewScaleMultiplier=1,this.viewOffsetX=0,this.viewOffsetY=0,this.viewOffsetZ=0,this.orbitMinPolarAngle=et(t.minOrbitPolarAngle,1e-6),this.orbitMaxPolarAngle=et(t.maxOrbitPolarAngle,Math.PI-1e-6),this.orbitRotateSpeed=et(t.orbitRotateSpeed,1),this.orbitAzimuth=et(t.initialOrbitAzimuth,sS),this.orbitPolar=Qn.clamp(et(t.initialOrbitPolar,rS),this.orbitMinPolarAngle,this.orbitMaxPolarAngle),this._applyCameraFromViewTransform(),this.renderOnSimulationStep=t.renderOnSimulationStep??!1,this.drawingSuspended=!1,this.referencePaths=[],this.referenceMetadata=null,this.referenceColor=ku,this.referenceRequestedVisible=!1,this.referenceVisible=!1,this.referenceDirty=!1,this.positionTraceEnabled=!1,this.measureEnabled=!1,this.positionTraceColor=zu,this.positionTraceRadiusPx=1.25,this.positionTracePoints=[],this.positionTraceMarkers=[],this.positionTraceMarkerLabels=[],this.positionTracePreview=null,this.drawnPositionTraceCount=0,this.drawnPositionTraceMarkerCount=0,this.drawnExtrusionCount=0,this.navigationCursorVisible=!1,this._animationLoopActive=!1,this._requestRenderHandle=null,this._lastWorld=null,this.extrusionPointCloud=new xS(this.scene,{chunkSize:65536,color:la,beadWidth:Jx,minPixelSize:Qx,zOffset:Ln}),this.extrusionPointCloud.setViewport(o,this.renderer.getPixelRatio()),this.stage=new Cx(this.scene,this.renderer),this._stageMovingMembers=new Set,this.root=new yi,this.scene.add(this.root),this._ownedOverlays=[];const d=new ht;d.setAttribute("position",new gt(new Float32Array([-qi,0,0,qi,0,0,0,-qi,0,0,qi,0,0,0,-qi,0,0,qi]),3)),d.setAttribute("color",new gt(new Float32Array(18),3)),this.axes=this._addOverlay(new Zo(d,new Rs({vertexColors:!0,transparent:!0,depthWrite:!1}))),this.referenceMaterial=new Rs({color:ku,transparent:!0,opacity:.95,depthWrite:!1,toneMapped:!1}),this.referenceLines=this._addOverlay(new Zo(new ht,this.referenceMaterial),900,!1),this.positionTraceMaterial=new kr({color:zu,size:ua,sizeAttenuation:!1,transparent:!0,opacity:.92,depthWrite:!1,toneMapped:!1}),this.positionTracePointsObject=this._addOverlay(new zr(new ht,this.positionTraceMaterial),920),this.positionTraceMarkerMaterial=new kr({color:Hu,size:ua+2,sizeAttenuation:!1,transparent:!0,opacity:.98,depthWrite:!1,toneMapped:!1}),this.positionTraceMarkersObject=this._addOverlay(new zr(new ht,this.positionTraceMarkerMaterial),930),this.positionTracePreviewMaterial=new kr({color:Hu,size:ua,sizeAttenuation:!1,transparent:!0,opacity:.64,depthWrite:!1,depthTest:!1,toneMapped:!1}),this.positionTracePreviewObject=this._addOverlay(new zr(new ht,this.positionTracePreviewMaterial),935,!1);const u=new ht;u.setAttribute("position",new gt(new Float32Array([-1,0,0,1,0,0,0,-1,0,0,1,0,0,0,-1,0,0,1]),3)),this.navigationCursorMaterial=new Rs({color:Kx,transparent:!0,opacity:.95,depthWrite:!1,depthTest:!1,toneMapped:!1}),this.navigationCursorObject=this._addOverlay(new Zo(u,this.navigationCursorMaterial),940,!1),this.sharedSphereGeometry=new ao(1,24,16),this.sharedCylinderGeometry=new oo(1,1,1,24,1,!1),this.orientedSphereGeometryCache=new Map,this.orientedCylinderGeometryCache=new Map,this.sphereMaterialCache=new Map,this.orientedSphereMaterial=new Qr({vertexColors:!0,roughness:.42,metalness:.1}),this.knotMarkerMaterial=new Si({color:kx}),this.circleMeshes=new Map,this.cableLines=new Lx(this.root,{linewidth:Ox}),this.cableLines.setResolution(r,o),this._lineScratch=new Float32Array((vc+1)*3),this.machineDetails=new Ux(this.root,{collectEdges:gS}),this.colorThemeId=null,this._applyColorTheme(Us),this.knotMarkers=[],this.forceSigns=[],this.forceSignConnectors=[],this._activeCircleIds=new Set,this._raycaster=new Dg,this._rayNdc=new Ge,this._rayPlane=new Xn(new B(0,0,1),0),this._rayPlaneNormal=new B(0,0,1),this._rayPlanePoint=new B,this._rayHit=new B,this._traceLabelRight=new B(1,0,0),this._traceLabelUp=new B(0,1,0),this._lastWidth=r,this._lastHeight=o,this._onWindowResize=null,t.autoResize!==!1&&typeof window<"u"&&(this._onWindowResize=()=>this._resizeToDisplaySize(),window.addEventListener("resize",this._onWindowResize))}_addOverlay(e,t=0,n=!0){return e.frustumCulled=!1,e.visible=n,t&&(e.renderOrder=t),e.userData.ownsGeometry=!0,e.userData.ownsMaterial=!0,this.scene.add(e),this._ownedOverlays.push(e),e}_ensurePool(e,t,n){for(;e.length<t;){const s=n();e.push(s),this.root.add(s)}}_clearPool(e,t=!1){for(const n of e)this.root.remove(n),t&&Ts(n);e.length=0}_viewportHeight(){var e,t,n,s,r,o;return Math.max(1,((t=(e=this.renderer)==null?void 0:e.domElement)==null?void 0:t.clientHeight)||((s=(n=this.renderer)==null?void 0:n.domElement)==null?void 0:s.height)||((r=this.canvas)==null?void 0:r.clientHeight)||((o=this.canvas)==null?void 0:o.height)||1)}setAnimationLoop(e){this._requestRenderHandle!=null&&typeof cancelAnimationFrame=="function"&&(cancelAnimationFrame(this._requestRenderHandle),this._requestRenderHandle=null),this._animationLoopActive=typeof e=="function",this.renderer.setAnimationLoop(e)}clearAnimationLoop(){this.setAnimationLoop(null)}requestRender(e=null){if(e&&(this._lastWorld=e),this.drawingSuspended||this._animationLoopActive||this._requestRenderHandle!=null)return;const t=()=>{this._requestRenderHandle=null,!(this.drawingSuspended||this._animationLoopActive)&&(this._lastWorld?this.update(this._lastWorld,0):this.renderer.render(this.scene,this.camera))};typeof requestAnimationFrame=="function"?this._requestRenderHandle=requestAnimationFrame(t):t()}setCanvasSize(e,t){!Number.isFinite(e)||!Number.isFinite(t)||e<=0||t<=0||(this.renderer.setSize(e,t,!1),this.cableLines.setResolution(e,t),this.extrusionPointCloud.setViewport(t,this.renderer.getPixelRatio()),this.camera.aspect=e/t,this.camera.updateProjectionMatrix(),this._lastWidth=e,this._lastHeight=t,this.requestRender())}setDrawingSuspended(e){this.drawingSuspended=!!e,this.drawingSuspended||this.requestRender()}setViewTransform({scaleMultiplier:e,offsetX:t,offsetY:n,offsetZ:s}={}){typeof e=="number"&&Number.isFinite(e)&&e>0&&(this.viewScaleMultiplier=e),typeof t=="number"&&Number.isFinite(t)&&(this.viewOffsetX=t),typeof n=="number"&&Number.isFinite(n)&&(this.viewOffsetY=n),typeof s=="number"&&Number.isFinite(s)&&(this.viewOffsetZ=s),this._applyCameraFromViewTransform(),this.requestRender()}setReferencePaths(e,t={}){this.referencePaths=Array.isArray(e)?e:[],t&&typeof t=="object"&&(t.metadata!==void 0&&(this.referenceMetadata=t.metadata||null),typeof t.visible=="boolean"&&(this.referenceRequestedVisible=t.visible),typeof t.color=="string"&&t.color.length>0&&(this.referenceColor=t.color)),this.referenceVisible=!!this.referenceRequestedVisible&&this.referencePaths.length>0,this.referenceDirty=!0,this.requestRender()}setPositionTraceEnabled(e,t={}){this.positionTraceEnabled=!!e,typeof t.color=="string"&&t.color.length>0&&(this.positionTraceColor=t.color),Number.isFinite(t.radiusPx)&&t.radiusPx>0&&(this.positionTraceRadiusPx=t.radiusPx),this.positionTraceMaterial.color.set(this.positionTraceColor),!this.positionTraceEnabled&&this.positionTracePointsObject.visible&&this._updatePointObject(this.positionTracePointsObject,[],Ln),this.requestRender()}setMeasureEnabled(e){this.measureEnabled=!!e,this.measureEnabled||this.clearPositionTracePreview(),this._syncPositionTraceMarkers(),this.requestRender()}clearPositionTrace({keepMarkers:e=!1}={}){this.positionTracePoints=[],this.drawnPositionTraceCount=0,this._updatePointObject(this.positionTracePointsObject,[],Ln),e||this.clearPositionTraceMarkers(),this.requestRender()}clearPositionTracePoints(){this.clearPositionTrace({keepMarkers:!0})}setNavigationCursorVisible(e){this.navigationCursorVisible=!!e,this.navigationCursorObject&&(this.navigationCursorObject.visible=this.navigationCursorVisible),this.requestRender()}clearPositionTraceMarkers(){this.positionTraceMarkers=[],this._clearPositionTraceMarkerLabels(),this.drawnPositionTraceMarkerCount=0,this._updatePointObject(this.positionTraceMarkersObject,[],cn),this.requestRender()}clearMeasureMarkers(){this.clearPositionTraceMarkers()}addPositionTraceMarker(e,t,n="",s=cn){!Number.isFinite(e)||!Number.isFinite(t)||(this.positionTraceMarkers.push({x:e,y:t,z:et(s,cn),label:n}),this._syncPositionTraceMarkers(),this.requestRender())}addMeasureMarker(e,t,n="",s=cn){this.addPositionTraceMarker(e,t,n,s)}setPositionTracePreview(e=null,t=""){this.positionTracePreview=this.measureEnabled&&e&&Number.isFinite(e.x)&&Number.isFinite(e.y)?{x:e.x,y:e.y,z:et(e.z,cn),label:t}:null,this._syncPositionTracePreview(),this.requestRender()}clearPositionTracePreview(){this.setPositionTracePreview(null)}clearExtrusions(){this.extrusionPointCloud.clear(),this.drawnExtrusionCount=0,this.requestRender()}_clientToCanvasPixels(e,t){const n=this.canvas.getBoundingClientRect();if(!n||n.width<=0||n.height<=0)return null;const s=Math.max(1,this.canvas.width||this.canvas.clientWidth||1),r=Math.max(1,this.canvas.height||this.canvas.clientHeight||1);return{x:(e-n.left)*(s/n.width),y:(t-n.top)*(r/n.height)}}getCameraPlaneNormal(){return this.camera.getWorldDirection(this._rayPlaneNormal),new $e(this._rayPlaneNormal.x,this._rayPlaneNormal.y,this._rayPlaneNormal.z)}projectClientToSim(e,t){return this.projectClientToPlane(e,t,{x:0,y:0,z:0},{x:0,y:0,z:1})}projectClientToPlane(e,t,n,s=null){const r=this._clientToCanvasPixels(e,t);return r?this._projectCanvasToPlane(r.x,r.y,n,s):null}resolvePositionTracePoint(e,t,n){const s=this._clientToCanvasPixels(t,n);if(!s)return null;const r=this._setRayFromCanvasPixel(s.x,s.y),o=r&&e?this._findPositionTraceSnap(e,r):null;if(o)return o;const a=this._projectCanvasToPlane(s.x,s.y,{x:0,y:0,z:0},{x:0,y:0,z:1});return!a||!Number.isFinite(a.x)||!Number.isFinite(a.y)?null:{point:{x:a.x,y:a.y,z:et(a.z,cn)},snapped:!1,entityId:null}}_projectCanvasToPlane(e,t,n,s=null){if(!n||!this._setRayFromCanvasPixel(e,t)||(this._rayPlaneNormal.set((s==null?void 0:s.x)??0,(s==null?void 0:s.y)??0,(s==null?void 0:s.z)??1),this._rayPlaneNormal.lengthSq()<=wt))return null;this._rayPlaneNormal.normalize(),this._rayPlanePoint.set(n.x??0,n.y??0,n.z??0),this._rayPlane.setFromNormalAndCoplanarPoint(this._rayPlaneNormal,this._rayPlanePoint);const r=this._raycaster.ray.intersectPlane(this._rayPlane,this._rayHit);return r?new $e(r.x,r.y,r.z):null}_setRayFromCanvasPixel(e,t){if(!Number.isFinite(e)||!Number.isFinite(t))return null;const n=Math.max(1,this.canvas.width||this.canvas.clientWidth||1),s=Math.max(1,this.canvas.height||this.canvas.clientHeight||1);return this._rayNdc.set(e/n*2-1,-(t/s)*2+1),this._raycaster.setFromCamera(this._rayNdc,this.camera),this._raycaster.ray}_findPositionTraceSnap(e,t){var r;if(!e||!t||typeof e.query!="function")return null;const n=Math.max(1,this.canvas.clientHeight||this.canvas.height||1);let s=null;for(const o of e.query([st])){const a=(r=e.getComponent(o,st))==null?void 0:r.pos;if(!jn(a))continue;const c=e.getComponent(o,zt);if(!c&&!e.getComponent(o,Ot))continue;const l=this._rayPlanePoint.set(a.x,a.y,a.z),d=l.clone().sub(t.origin).dot(t.direction);if(!(d>0))continue;const u=Number.isFinite(c==null?void 0:c.radius)?Math.max(0,c.radius):0,h=eo(this.camera,l,n)??0,f=Math.max(u,tS*h);if(!(f>0))continue;const g=t.distanceSqToPoint(l);g<=f*f&&(!s||d<s.depth||Math.abs(d-s.depth)<=wt&&g<s.distSq)&&(s={entityId:o,pos:a,depth:d,distSq:g})}return s?{point:{x:s.pos.x,y:s.pos.y,z:s.pos.z},snapped:!0,entityId:s.entityId}:null}_updatePointObject(e,t,n=0){var c,l,d;if(!e)return;const s=Array.isArray(t)?t:[],r=new Float32Array(s.length*3);for(let u=0;u<s.length;u+=1)r[u*3]=((c=s[u])==null?void 0:c.x)??0,r[u*3+1]=((l=s[u])==null?void 0:l.y)??0,r[u*3+2]=((d=s[u])==null?void 0:d.z)??n;const o=new ht;o.setAttribute("position",new gt(r,3)),e.material&&(e.material.vertexColors=!1);const a=e.geometry;e.geometry=o,e.visible=s.length>0,a==null||a.dispose()}_syncReferencePaths(){if(!this.referenceDirty)return;if(this.referenceVisible=!!this.referenceRequestedVisible&&this.referencePaths.length>0,this.referenceMaterial.color.set(this.referenceColor),!this.referenceVisible){this.referenceLines.visible=!1,this.referenceDirty=!1;return}const e=[];for(const s of this.referencePaths)!Array.isArray(s==null?void 0:s.start)||!Array.isArray(s==null?void 0:s.end)||e.push(et(s.start[0],0),et(s.start[1],0),et(s.start[2],0),et(s.end[0],0),et(s.end[1],0),et(s.end[2],0));const t=new ht;t.setAttribute("position",new gt(new Float32Array(e),3));const n=this.referenceLines.geometry;this.referenceLines.geometry=t,this.referenceLines.visible=e.length>0,n==null||n.dispose(),this.referenceDirty=!1}_syncExtrusions(e){var o;const t=e.query([vt]);if(t.length===0){(this.drawnExtrusionCount!==0||this.extrusionPointCloud.totalPoints!==0)&&this.clearExtrusions();return}const n=e.getComponent(t[0],vt),s=Array.isArray(n==null?void 0:n.extrusions)?n.extrusions:[];if(s.length===this.drawnExtrusionCount)return;this.drawnExtrusionCount>s.length&&(this.extrusionPointCloud.clear(),this.drawnExtrusionCount=0);const r=e.getResource("machineColors");for(let a=this.drawnExtrusionCount;a<s.length;a+=1){const c=s[a],l=_S(c,n);if(l){const d=c.qualityColor||((o=r==null?void 0:r.get(c.machineId))==null?void 0:o.extrusionColor)||c.color||la;this.extrusionPointCloud.appendPoint(l.x,l.y,l.z,d)}}this.extrusionPointCloud.flushUpdates(),this.drawnExtrusionCount=s.length}samplePositionTrace(e){var r;if(!this.positionTraceEnabled)return;let t;if(this.positionTraceEntity!=null)t=(r=e.getComponent(this.positionTraceEntity,st))==null?void 0:r.pos;else{const[o]=e.query([vt]),a=o==null?null:e.getComponent(o,vt);t=(a==null?void 0:a.tipPos)||(a==null?void 0:a.centerPos)}if(!t||!Number.isFinite(t.x)||!Number.isFinite(t.y))return;const n=et(t.z,Ln),s=this.positionTracePoints.at(-1);(!s||Math.abs(s.x-t.x)>1e-9||Math.abs(s.y-t.y)>1e-9||Math.abs((s.z??Ln)-n)>1e-9)&&this.positionTracePoints.push({x:t.x,y:t.y,z:n})}_syncPositionTrace(e){if(!this.positionTraceEnabled){this.positionTracePointsObject.visible&&this._updatePointObject(this.positionTracePointsObject,[],Ln);return}this.samplePositionTrace(e),(this.positionTracePoints.length!==this.drawnPositionTraceCount||this.positionTracePointsObject.visible!==this.positionTracePoints.length>0)&&(this.drawnPositionTraceCount=this.positionTracePoints.length,this.positionTraceMaterial.color.set(this.positionTraceColor),this._updatePointObject(this.positionTracePointsObject,this.positionTracePoints,Ln))}_syncPositionTraceMarkers(){var t,n;if(!this.measureEnabled){this.positionTraceMarkersObject.visible&&this._updatePointObject(this.positionTraceMarkersObject,[],cn),Pr(this.positionTraceMarkerLabels,!1);return}(this.positionTraceMarkers.length!==this.drawnPositionTraceMarkerCount||this.positionTraceMarkersObject.visible!==this.positionTraceMarkers.length>0)&&(this.drawnPositionTraceMarkerCount=this.positionTraceMarkers.length,this._updatePointObject(this.positionTraceMarkersObject,this.positionTraceMarkers,cn));const e=Math.max(1,((t=this.canvas)==null?void 0:t.clientHeight)||((n=this.canvas)==null?void 0:n.height)||1);for(let s=0;s<this.positionTraceMarkers.length;s+=1){const r=this.positionTraceMarkers[s],o=(r==null?void 0:r.label)||"";let a=this.positionTraceMarkerLabels[s];a||(a=da("trace",o,{renderOrder:936}),this.positionTraceMarkerLabels[s]=a,this.scene.add(a)),fa(a,o,"trace"),this._positionTraceLabelAt(a,r,e),a.visible=!!o}for(let s=this.positionTraceMarkers.length;s<this.positionTraceMarkerLabels.length;s+=1){const r=this.positionTraceMarkerLabels[s];r&&(this.scene.remove(r),Ts(r))}this.positionTraceMarkerLabels.length=this.positionTraceMarkers.length}_syncPositionTracePreview(){var t,n;if(!this.positionTracePreview){this._updatePointObject(this.positionTracePreviewObject,[],cn),this.positionTracePreviewLabel&&(this.positionTracePreviewLabel.visible=!1);return}this._updatePointObject(this.positionTracePreviewObject,[this.positionTracePreview],cn);const e=this.positionTracePreview.label||"";this.positionTracePreviewLabel||(this.positionTracePreviewLabel=da("preview",e,{renderOrder:936,opacity:.82}),this.scene.add(this.positionTracePreviewLabel)),fa(this.positionTracePreviewLabel,e,"preview"),this._positionTraceLabelAt(this.positionTracePreviewLabel,this.positionTracePreview,Math.max(1,((t=this.canvas)==null?void 0:t.clientHeight)||((n=this.canvas)==null?void 0:n.height)||1)),this.positionTracePreviewLabel.visible=!!e}_positionTraceLabelAt(e,t,n){if(!e||!t)return;const s=this._rayPlanePoint.set(t.x,t.y,et(t.z,cn)),r=eo(this.camera,s,n)??1/Math.max(1,n),o=this._traceLabelRight.set(1,0,0).applyQuaternion(this.camera.quaternion).normalize(),a=this._traceLabelUp.set(0,1,0).applyQuaternion(this.camera.quaternion).normalize();e.position.copy(s).addScaledVector(o,(Gu*.5+eS)*r).addScaledVector(a,Vu*.15*r),e.scale.set(Gu*r,Vu*r,1)}_clearPositionTraceMarkerLabels(){for(const e of this.positionTraceMarkerLabels)e&&(this.scene.remove(e),Ts(e));this.positionTraceMarkerLabels=[]}_syncExtruder(e){const[t]=e.query([vt]);if(t==null)return;const n=e.getComponent(t,vt),s=(n==null?void 0:n.coldEndPos)||(n==null?void 0:n.centerPos),r=(n==null?void 0:n.tipPos)||(n==null?void 0:n.centerPos);if(!s||!r)return;const o=this._lineScratch;o[0]=s.x,o[1]=s.y,o[2]=s.z||0,o[3]=r.x,o[4]=r.y,o[5]=r.z||0,this.cableLines.addPolyline(o,2,Zx)}_applyColorTheme(e){this.colorThemeId=e;const t=Sh(e);this.colorTheme=t,this.stage.setColors(t.backdrop,t.floor);const n=this.axes.geometry.attributes.color,s=new Oe;t.axes.forEach((o,a)=>{s.set(o),n.setXYZ(a*2,s.r,s.g,s.b),n.setXYZ(a*2+1,s.r,s.g,s.b)}),n.needsUpdate=!0,this.axes.material.opacity=t.axesOpacity,this.machineDetails.setTheme(t);const r=e==="contrast";this.orientedSphereMaterial.roughness=r?.85:.3,this.orientedSphereMaterial.metalness=r?0:.65,this.extrusionPointCloud.setShading(t.printShading),this.clearExtrusions(),this.requestRender()}measureRenderBlock(e,t,n){var r;const s=(r=e==null?void 0:e.getResource)==null?void 0:r.call(e,"performanceMonitor");return s!=null&&s.enabled&&typeof s.measureBlock=="function"?s.measureBlock(`RenderSystem3D.${t}`,n):n()}update(e,t=0){var r,o;const n=(r=e==null?void 0:e.getResource)==null?void 0:r.call(e,"performanceMonitor");if(!(n!=null&&n.enabled))return this._updateImpl(e,t);const s=performance.now();try{return this._updateImpl(e,t)}finally{(o=n.measureSample)==null||o.call(n,"RenderSystem3D.update.inner",performance.now()-s)}}_updateImpl(e,t){var n;if(e){this._lastWorld=e;const s=((n=e.getResource)==null?void 0:n.call(e,"colorTheme"))??Us;s!==this.colorThemeId&&this._applyColorTheme(s)}this.drawingSuspended||!this.renderOnSimulationStep&&Number.isFinite(t)&&t>0||(this.measureRenderBlock(e,"_syncStage",()=>this._syncStage(e)),this.measureRenderBlock(e,"_syncMachineDetails",()=>this.machineDetails.update(e)),this.measureRenderBlock(e,"_syncCircles",()=>this._syncCircles(e)),this.cableLines.begin(),this.measureRenderBlock(e,"_syncExtruder",()=>this._syncExtruder(e)),this.measureRenderBlock(e,"_syncCable",()=>this._syncCable(e)),this.cableLines.end(),this.measureRenderBlock(e,"_syncReferencePaths",()=>this._syncReferencePaths()),this.measureRenderBlock(e,"_syncExtrusions",()=>this._syncExtrusions(e)),this.measureRenderBlock(e,"_syncPositionTrace",()=>this._syncPositionTrace(e)),this.measureRenderBlock(e,"_syncPositionTraceMarkers",()=>this._syncPositionTraceMarkers()),this.measureRenderBlock(e,"_syncPositionTracePreview",()=>this._syncPositionTracePreview()),this.measureRenderBlock(e,"the_rest",()=>{this.camera.position.copy(this._fixedCameraPosition),this.camera.quaternion.copy(this._fixedCameraQuaternion),this.camera.updateMatrixWorld()}),this.measureRenderBlock(e,"this.renderer.render",()=>this.renderer.render(this.scene,this.camera)))}resetVisuals(){this.machineDetails.reset();for(const e of this.circleMeshes.values())this.root.remove(e);this.circleMeshes.clear(),this._clearPool(this.knotMarkers,!1),this._clearPool(this.forceSigns,!0),this._clearPool(this.forceSignConnectors,!0),this.clearExtrusions(),this.clearPositionTrace({keepMarkers:!0}),this.positionTraceEntity=null,this.referencePaths=[],this.referenceVisible=!1,this.referenceRequestedVisible=!1,this.referenceDirty=!0,this._syncReferencePaths()}dispose(){this.clearAnimationLoop(),this.resetVisuals();for(const e of[this.sphereMaterialCache,this.orientedSphereGeometryCache,this.orientedCylinderGeometryCache]){for(const t of e.values())t.dispose();e.clear()}this.orientedSphereMaterial.dispose(),this.knotMarkerMaterial.dispose(),this.sharedSphereGeometry.dispose(),this.sharedCylinderGeometry.dispose(),this.stage.dispose(),this.cableLines.dispose(),this.machineDetails.dispose(),this.extrusionPointCloud.dispose(),this._onWindowResize&&typeof window<"u"&&window.removeEventListener("resize",this._onWindowResize),this.renderer.dispose();for(const e of this._ownedOverlays)this.scene.remove(e),Ts(e);this._clearPositionTraceMarkerLabels(),this.positionTracePreviewLabel&&(this.scene.remove(this.positionTracePreviewLabel),Ts(this.positionTracePreviewLabel),this.positionTracePreviewLabel=null)}_resizeToDisplaySize(){const e=this.canvas.getBoundingClientRect(),t=Math.max(1,Math.round(e.width||this.canvas.clientWidth||this.canvas.width||1)),n=Math.max(1,Math.round(e.height||this.canvas.clientHeight||this.canvas.height||1));(t!==this._lastWidth||n!==this._lastHeight)&&this.setCanvasSize(t,n)}_syncStage(e){var r,o,a;const t=this._stageMovingMembers;t.clear();for(const c of e.query([Ns]))for(const l of((r=e.getComponent(c,Ns))==null?void 0:r.members)??[])t.add(l);let n=qx,s=Yx;for(const c of e.query([st,zt])){const l=(o=e.getComponent(c,st))==null?void 0:o.pos;if(!l)continue;const d=(a=e.getComponent(c,zt))==null?void 0:a.radius,u=Number.isFinite(d)&&d>0?d:0;s=Math.max(s,Math.abs(l.x)+u,Math.abs(l.y)+u),t.has(c)||(n=Math.min(n,(l.z||0)-u))}this.stage.setLayout({reach:s+$x,floorZ:n-jx})}_syncCircles(e){var t,n,s,r;this._activeCircleIds.clear();for(const o of e.query([st,zt,Ot])){const a=e.getComponent(o,Ot);if(!a||a.shape!=="circle"&&a.shape!=="cylinder"||this.machineDetails.handles(o))continue;this._activeCircleIds.add(o);const c=(t=e.getComponent(o,st))==null?void 0:t.pos,l=(n=e.getComponent(o,zt))==null?void 0:n.radius;if(!c||!Number.isFinite(l)||l<=0)continue;const d=e.getComponent(o,ei),u=(s=e.getComponent(o,ns))==null?void 0:s.quaternion,h=a.shape==="cylinder",f=h?this._getCachedDualGeometry(this.orientedCylinderGeometryCache,this.sharedCylinderGeometry,this.colorTheme.rotor??a.color,this.colorTheme.rotorBack):u?this._getCachedDualGeometry(this.orientedSphereGeometryCache,this.sharedSphereGeometry,a.color,fd):this.sharedSphereGeometry,g=h||u?this.orientedSphereMaterial:this._getSphereMaterial(a.color);let _=this.circleMeshes.get(o);_?(_.geometry!==f&&(_.geometry=f),_.material!==g&&(_.material=g)):(_=new Et(f,g),this.circleMeshes.set(o,_),this.root.add(_)),_.position.set(c.x,c.y,c.z);const m=Number.isFinite(a.height)&&a.height>0?a.height:l;_.scale.set(l,h?m:l,l);const p=e.getComponent(o,th)?(r=e.getComponent(o,In))==null?void 0:r.cablePlaneNormal:null;if(p)_.quaternion.setFromUnitVectors(Wu,new B(p.x,p.y,p.z).normalize());else if(h){const E=$d(d),S=new ni().setFromUnitVectors(Wu,new B(E.x,E.y,E.z).normalize());u?_.quaternion.set(u.x,u.y,u.z,u.w).multiply(S):_.quaternion.copy(S)}else u?_.quaternion.set(u.x,u.y,u.z,u.w):_.quaternion.identity()}for(const[o,a]of this.circleMeshes.entries())this._activeCircleIds.has(o)||(this.root.remove(a),this.circleMeshes.delete(o))}_syncCable(e){var m,p,E,S;const t=e.query([vn]);if(t.length===0){Pr(this.knotMarkers,!1),Pr(this.forceSigns,!1),Pr(this.forceSignConnectors,!1);return}const n=Qc(e)&&e.getResource("layeringRenderWraps")!==!1,s=e.getResource("showConstraintForces")!==!1,r=e.getResource("highlightSlackLines")===!0,o=this.colorTheme,a=y=>{var A;return o.line??((A=e.getComponent(y,Ot))==null?void 0:A.color)??la},c=cS(e),l=[],d=[],u=[],h=[];for(const y of t){const A=e.getComponent(y,vn);if(!A||!Array.isArray(A.jointEntities)||A.jointEntities.length===0)continue;for(const I of A.jointEntities){const x=e.getComponent(I,Vt);if(!x)continue;const v=x.attachmentPointA_world.distanceTo(x.attachmentPointB_world)>x.restLength+1e-6;l.push({joint:x,color:v||!r?a(I):o.slack,taut:v}),s&&h.push({joint:x,text:dS(fS(x)),upDirection:c})}for(let I=1;I<A.linkTypes.length-1;I+=1){if(A.linkTypes[I]!=="rolling"&&A.linkTypes[I]!=="hybrid"||I>=A.jointEntities.length)continue;const x=e.getComponent(A.jointEntities[I-1],Vt),v=e.getComponent(A.jointEntities[I],Vt);if(!x||!v)continue;const b=x.entityB,P=(m=e.getComponent(b,st))==null?void 0:m.pos,N=(p=e.getComponent(b,zt))==null?void 0:p.radius,k=Number.isFinite(N)?N+(n?Math.max(0,A.cableHalfWidth??0):0):N;if(!P||!Number.isFinite(k)||k<=wt)continue;const K=po(ha(e,b,this.defaultPlaneNormal)),Q=x.attachmentPointA_world.distanceTo(x.attachmentPointB_world)>x.restLength+1e-6&&v.attachmentPointA_world.distanceTo(v.attachmentPointB_world)>v.restLength+1e-6;d.push({center:P,radius:k,basis:K,startAngle:Gr(x.attachmentPointB_world,P,K),endAngle:Gr(v.attachmentPointA_world,P,K),cw:!!A.cw[I],color:Q||!r?a(A.jointEntities[I]):o.slack})}const T=A.linkTypes.length,C=T>1?[0,T-1]:[0];for(const I of C){if(A.linkTypes[I]==="hybrid"){const v=I===0,b=A.jointEntities[v?0:T-2],P=e.getComponent(b,Vt);if(P){const N=v?P.entityA:P.entityB,k=(E=e.getComponent(N,st))==null?void 0:E.pos,K=(S=e.getComponent(N,zt))==null?void 0:S.radius;if(k&&Number.isFinite(K)&&K>wt){const Q=po(ha(e,N,this.defaultPlaneNormal));lS(e,d,A,I,k,K,v?P.attachmentPointA_world:P.attachmentPointB_world,Q,a(b),n)}}}const x=this._buildKnotMarkerSpec(e,A,I);x&&u.push(x)}}this._ensurePool(this.knotMarkers,u.length,()=>{const y=new Et(this.sharedSphereGeometry,this.knotMarkerMaterial);return y.frustumCulled=!1,y}),this._ensurePool(this.forceSigns,h.length,()=>{const y=da("force","0.00 N",{renderOrder:950,sizeAttenuation:!1,fallbackColor:16765773});return y.scale.set(Hc,Gc,1),y}),this._ensurePool(this.forceSignConnectors,h.length,()=>this._createForceSignConnector());const f=this._viewportHeight();mS(h,this.camera,f);const g=this._lineScratch;for(const y of l){const A=y.taut?1:Fx;ud(g,y.joint.attachmentPointA_world,y.joint.attachmentPointB_world,y.joint.restLength,c,A),this.cableLines.addPolyline(g,A+1,y.color)}for(const y of d){const A=uS(g,y.center,y.radius,y.basis,y.startAngle,y.endAngle,y.cw);this.cableLines.addPolyline(g,A,y.color)}for(let y=0;y<this.knotMarkers.length;y+=1){const A=this.knotMarkers[y],T=u[y];A.visible=!!T,T&&(A.position.set(T.position.x,T.position.y,T.position.z),A.scale.setScalar(T.radius))}const _=pS(this.camera,f);for(let y=0;y<this.forceSigns.length;y+=1){const A=this.forceSigns[y],T=this.forceSignConnectors[y],C=h[y],I=!!(C!=null&&C.position&&(C!=null&&C.jointPosition));if(A.visible=I,T&&(T.visible=I),!!I&&(fa(A,C.text,"force"),A.position.copy(C.position),A.scale.set(_.width,_.height,1),T)){const x=T.geometry.attributes.position.array;x[0]=C.jointPosition.x,x[1]=C.jointPosition.y,x[2]=C.jointPosition.z,x[3]=C.position.x,x[4]=C.position.y,x[5]=C.position.z,T.geometry.attributes.position.needsUpdate=!0}}}_buildKnotMarkerSpec(e,t,n){var y,A,T;const s=t.linkTypes[n];if(s!=="hybrid"&&s!=="hybrid-attachment")return null;const r=n===0,o=e.getComponent(t.jointEntities[r?0:t.jointEntities.length-1],Vt);if(!o)return null;const a=r?o.entityA:o.entityB,c=r?o.attachmentPointA_world:o.attachmentPointB_world;if(!c)return null;if(s==="hybrid-attachment")return{position:c.clone(),radius:Bu};const l=(y=e.getComponent(a,st))==null?void 0:y.pos,d=(A=e.getComponent(a,zt))==null?void 0:A.radius;if(!l||!Number.isFinite(d)||!(d>wt))return null;const u=po(ha(e,a,this.defaultPlaneNormal)),f=Qc(e)?Math.max(0,t.cableHalfWidth??0):0,g=Math.max(0,ih(e,t,n)),_=d+f,m=jd(g,d,f,0).phi,p=Gr(c,l,u)+((T=t.cw)!=null&&T[n]?-m:m),E=Math.cos(p),S=Math.sin(p);return{position:new $e(l.x+u.u.x*_*E+u.v.x*_*S,l.y+u.u.y*_*E+u.v.y*_*S,l.z+u.u.z*_*E+u.v.z*_*S),radius:Bu}}_createForceSignConnector(){const e=new ht;e.setAttribute("position",new gt(new Float32Array(6),3));const t=new ed(e,new Rs({color:Gx,transparent:!0,opacity:.72,depthTest:!1,depthWrite:!1,toneMapped:!1}));return t.renderOrder=949,t.frustumCulled=!1,t.userData.ownsGeometry=!0,t.userData.ownsMaterial=!0,t}_getCachedDualGeometry(e,t,n,s){const r=typeof n=="string"&&n.length>0?n:"#a0a0a0",o=`${r}|${s}`;let a=e.get(o);return a||(a=hS(t,r,s),e.set(o,a)),a}_getSphereMaterial(e){const t=typeof e=="string"&&e.length>0?e:"#a0a0a0";let n=this.sphereMaterialCache.get(t);return n||(n=new Qr({color:t,roughness:.42,metalness:.1}),this.sphereMaterialCache.set(t,n)),n}_getViewTarget(){return this._baseViewTarget.clone().add(new B(et(this.viewOffsetX,0),et(this.viewOffsetY,0),et(this.viewOffsetZ,0)))}getViewPlaneMetrics(e=this.viewScaleMultiplier){const t=Math.max(1,this.canvas.height||this.canvas.clientHeight||1),s=2*(this._baseCameraDistance/e)*Math.tan(Qn.degToRad(this.camera.fov)*.5)/t,r=new B(1,0,0).applyQuaternion(this.camera.quaternion).normalize(),o=new B(0,1,0).applyQuaternion(this.camera.quaternion).normalize(),a=this._getViewTarget();return{target:new $e(a.x,a.y,a.z),right:new $e(r.x,r.y,r.z),up:new $e(o.x,o.y,o.z),worldUnitsPerPixel:s}}_applyCameraFromViewTransform(){const e=this._getViewTarget(),t=this._baseCameraDistance/this.viewScaleMultiplier,n=Math.sin(this.orbitPolar)*t;if(this.camera.near=Math.max(oS,t*aS),this.camera.updateProjectionMatrix(),this.camera.up.set(0,0,1),this.camera.position.copy(e).add(new B(Math.cos(this.orbitAzimuth)*n,Math.sin(this.orbitAzimuth)*n,Math.cos(this.orbitPolar)*t)),this.camera.lookAt(e),this.camera.updateMatrixWorld(),this.navigationCursorObject){const s=Math.max(nS,this.getViewPlaneMetrics().worldUnitsPerPixel*iS);this.navigationCursorObject.position.copy(e),this.navigationCursorObject.scale.setScalar(s),this.navigationCursorObject.visible=this.navigationCursorVisible}this._fixedCameraPosition=this.camera.position.clone(),this._fixedCameraQuaternion=this.camera.quaternion.clone()}rotateOrbitByPixels(e,t){if(!Number.isFinite(e)||!Number.isFinite(t))return;const n=Math.max(1,this.canvas.clientWidth||this.canvas.width||1),s=Math.max(1,this.canvas.clientHeight||this.canvas.height||1);this.orbitAzimuth-=e/n*Math.PI*this.orbitRotateSpeed,this.orbitPolar=Qn.clamp(this.orbitPolar+-t/s*Math.PI*this.orbitRotateSpeed,this.orbitMinPolarAngle,this.orbitMaxPolarAngle),this._applyCameraFromViewTransform(),this.requestRender()}}function _S(i,e=null){var s,r;if(!i)return null;const t=i.machineId?((s=e==null?void 0:e.machineTips)==null?void 0:s[i.machineId])||((r=e==null?void 0:e.machineCenters)==null?void 0:r[i.machineId]):(e==null?void 0:e.tipPos)||(e==null?void 0:e.centerPos);if(Array.isArray(i.pos)&&i.pos.length>=2)return{x:et(i.pos[0],et(t==null?void 0:t.x,0)),y:et(i.pos[1],et(t==null?void 0:t.y,0)),z:et(i.pos[2],et(t==null?void 0:t.z,Ln))};if(jn(i))return i;const n=i.position||i.point||i.tipPos;return jn(n)?n:t&&Number.isFinite(t.x)&&Number.isFinite(t.y)?{x:et(t.x,0),y:et(t.y,0),z:et(t.z,Ln)}:null}const yS=`
uniform float uBeadWidth;
uniform float uMinPixelSize;
uniform float uViewportHeight;
varying vec3 vColor;
void main() {
  vColor = color;
  vec4 mvPosition = modelViewMatrix * vec4(position, 1.0);
  gl_Position = projectionMatrix * mvPosition;
  float pixelsPerUnit = projectionMatrix[1][1] * 0.5 * uViewportHeight / max(-mvPosition.z, 1e-6);
  gl_PointSize = max(uMinPixelSize, uBeadWidth * pixelsPerUnit);
}`,vS=`
uniform float uShading;
varying vec3 vColor;
void main() {
  vec2 p = gl_PointCoord * 2.0 - 1.0;
  float r = length(p);
  float coverage = 1.0 - smoothstep(1.0 - min(fwidth(r), 0.5), 1.0, r);
  if (coverage <= 0.0) discard;
  vec3 normal = vec3(p.x, -p.y, sqrt(max(0.0, 1.0 - r * r)));
  float diffuse = max(dot(normal, normalize(vec3(-0.35, 0.55, 0.75))), 0.0);
  gl_FragColor = vec4(vColor * mix(1.0, 0.42 + 0.68 * diffuse, uShading), coverage);
  #include <colorspace_fragment>
}`;class xS{constructor(e,{chunkSize:t,color:n,beadWidth:s,minPixelSize:r,zOffset:o}){this.scene=e,this.chunkSize=t,this.color=n,this.zOffset=o,this._minPixelSize=r,this.material=new Mn({uniforms:{uBeadWidth:{value:s},uMinPixelSize:{value:r},uViewportHeight:{value:1},uShading:{value:1}},vertexShader:yS,fragmentShader:vS,vertexColors:!0,alphaToCoverage:!0,blending:wh,blendSrc:Ca,blendDst:Aa,blendSrcAlpha:Aa,blendDstAlpha:Ca}),this.chunks=[],this.totalPoints=0,this._color=new Oe(n)}setShading(e){this.material.uniforms.uShading.value=e}setViewport(e,t){this.material.uniforms.uViewportHeight.value=e*t,this.material.uniforms.uMinPixelSize.value=this._minPixelSize*t}dispose(){this.clear(),this.material.dispose()}clear(){for(const e of this.chunks)this.scene.remove(e.points),e.geometry.dispose();this.chunks.length=0,this.totalPoints=0}appendPoint(e,t,n,s=this.color){let r=this.chunks.at(-1);(!r||r.count>=this.chunkSize)&&(r=this._createChunk(),this.chunks.push(r));const o=r.count*3;r.positions[o]=e,r.positions[o+1]=t,r.positions[o+2]=n+this.zOffset,this._color.set(s||this.color),r.colors[o]=this._color.r,r.colors[o+1]=this._color.g,r.colors[o+2]=this._color.b,r.count+=1,this.totalPoints+=1,r.geometry.setDrawRange(0,r.count),r.dirtyStart=Math.min(r.dirtyStart,o),r.dirtyEnd=Math.max(r.dirtyEnd,o+3)}flushUpdates(){for(const e of this.chunks)if(e.dirtyEnd>e.dirtyStart){for(const t of[e.geometry.attributes.position,e.geometry.attributes.color]){const n=Math.max(0,e.dirtyEnd-e.dirtyStart);typeof t.addUpdateRange=="function"?t.addUpdateRange(e.dirtyStart,n):t.updateRange&&(t.updateRange.offset=e.dirtyStart,t.updateRange.count=n),t.needsUpdate=!0}e.dirtyStart=1/0,e.dirtyEnd=-1/0}}_createChunk(){const e=new Float32Array(this.chunkSize*3),t=new Float32Array(this.chunkSize*3),n=new ht,s=new gt(e,3).setUsage(as),r=new gt(t,3).setUsage(as);n.setAttribute("position",s),n.setAttribute("color",r),n.setDrawRange(0,0);const o=new zr(n,this.material);return o.frustumCulled=!1,o.renderOrder=850,o.userData.ownsGeometry=!0,this.scene.add(o),{geometry:n,points:o,positions:e,colors:t,count:0,dirtyStart:1/0,dirtyEnd:-1/0}}}function SS(i,{cableSolverBackend:e=void 0}={}){i.getResource("physicsSubsteps")===void 0&&i.setResource("physicsSubsteps",1),e===void 0&&(e=i.getResource("cableSolverBackend")),e===void 0&&(e=Zd()),i.setResource("cableSolverBackend",e),i.setResource("physicsEngine",e.physicsEngine),i.setResource("physicsArtifact",e.artifactInfo??null),i.registerSystem(new Vs),i.registerSystem(new Kd(e)),i.systems.at(-1).physicsSubstep=!0,i.systems.at(-1).physicsSubsteps=n=>{const s=n.getResource("physicsSubsteps");return s>1&&n.query([Ns]).length&&n.query([vn]).length?s:1},i.registerSystem(new fh);const t=i.getResource("flightRecorder");t&&i.registerSystem(t)}const MS=new $e(0,0,1);function bS(i,{canvas:e,mode:t="3d"}={}){var r,o,a,c;if(t!=="3d")throw new Error(`registerSceneSystems: unsupported mode "${t}"`);const n=i.getResource("renderSystem");if(i.systems.length===0){const l=new Ec(e,i,document.getElementById("pauseBtn"));l.scaleMultiplier=1.1,l.viewOffsetX=0,l.viewOffsetY=0,i.registerSystem(l),SS(i);const d=new pa(e,{planeNormal:MS,targetX:0,targetY:0,cameraZ:2.2/Math.max(.02,l.scaleMultiplier),initialOrbitAzimuth:-Math.PI*.25,initialOrbitPolar:1.05,controlsEnabled:!1,renderOnSimulationStep:!1});(r=d.setViewTransform)==null||r.call(d,{scaleMultiplier:l.scaleMultiplier,offsetX:0,offsetY:0}),i.setResource("renderSystem",d)}else n instanceof pa&&n.setCanvasSize(e.clientWidth,e.clientHeight);(a=(o=i.systems.find(l=>l instanceof fh))==null?void 0:o.update)==null||a.call(o,i,0);const s=i.getResource("renderSystem");s instanceof pa&&((c=s.update)==null||c.call(s,i,0))}function _d(i,e={}){const t=Ip(Lp(Pp(i),e.scenePrimPath));if(!t.valid)throw new Error(t.warnings.join(`
`));const n=typeof e.namespace=="string"&&e.namespace.length>0?e.namespace:null;return Vp(t,{...e,namespace:n})}function ES(i,e,t,n={}){Wp(i,_d(e,{...n,canvas:t})),bS(i,{canvas:t,mode:"3d"})}const TS={"hp4.usda":{dark:"#77adff",light:"#204ba2"},"hp4_worn_bearings.usda":{dark:"#ff8276",light:"#a22831"},"hp3.usda":{dark:"#f5dc56",light:"#806000"},"four_high_anchors.usda":{dark:"#f0f2f4",light:"#30343e"},"cubecorners.usda":{dark:"#58dfbb",light:"#006858"},"slideprinter_multi_unit.usda":{dark:"#e09aff",light:"#943589"},"slideprinter.usda":{dark:"#af9bff",light:"#5d3299"},"slideprinter_hexagon.usda":{dark:"#9ad96b",light:"#446819"},"slideprinter_single_pinholes.usda":{dark:"#ffb155",light:"#a34a08"},"hp5.usda":{dark:"#ff8ebc",light:"#af165f"},"hp5_pulley_reduced.usda":{dark:"#5ddaf9",light:"#006080"},"copacabana.usda":{dark:"#d8ad92",light:"#663f30"}};async function AS(i){const e=await fetch(i,{cache:"no-cache"});if(!e.ok)throw new Error(`Failed to fetch USDA from ${i}: ${e.status}`);const t=await e.text();if(t.trim().startsWith("<"))throw new Error(`Fetch for ${i} returned HTML, not a USDA file.`);return t}const yd=i=>Math.min(255,Math.max(0,Math.round(i))).toString(16).padStart(2,"0");function qu(i){if(!Array.isArray(i)||i.length<3)return null;const e=i.slice(0,3).map(Number);if(!e.every(Number.isFinite))return null;const t=Math.max(...e.map(Math.abs))>1?1:255;return`#${e.map(n=>yd(n*t)).join("")}`}function As(i,e,t=.5){const n=a=>{const c=typeof a=="string"&&a.trim().toLowerCase().match(/^#?([0-9a-f]{6})$/);if(!c)return null;const l=parseInt(c[1],16);return[l>>16&255,l>>8&255,l&255]},s=n(i),r=n(e);if(!s||!r)return i;const o=Math.min(Math.max(Number.isFinite(t)?t:.5,0),1);return`#${s.map((a,c)=>yd(a*(1-o)+r[c]*o)).join("")}`}function CS(i){return i?{spool:As("#a0a0a0",i,.65),anchor:As("#aaaaaa",i,.55),pinhole:As("#cccccc",i,.5),cable:As("#ffff00",i,.6),rigidGroup:As("#55ff88",i,.55)}:null}function Yu(i){var t,n;if(!i)return"/World/SlideprinterScene";const e=(n=(t=i==null?void 0:i.ast)==null?void 0:t.descriptor)==null?void 0:n.defaultPrim;if(typeof e=="string"&&e.length>0){for(const s of[`/${e}`,`/World/${e}`])if(i.GetPrimAtPath(s))return s}try{for(const[s,r]of i.Traverse()){if(!s||(r==null?void 0:r.type)!=="definition")continue;const o=ke(r,"ecs:tags");if(Array.isArray(o)&&o.includes("Spool")||r.defType==="CableJoint"){const a=s.trim(),c=a.lastIndexOf("/"),l=c>0?a.slice(0,c):a!=="/"?"/":null;if(l&&i.GetPrimAtPath(l))return l}}}catch(s){console.warn("hp-sim-3d: failed to derive scene root, falling back to default.",s)}return"/World/SlideprinterScene"}function RS(i,e){const t=e?i==null?void 0:i.GetPrimAtPath(e):null;if(!t)return{tintColor:null,extrusionColor:null};const n=ke(t,"machine:tintColor")??ke(t,"machine:tint"),s=ke(t,"machine:extrusionColor");return{tintColor:n?qu(n):null,extrusionColor:s?qu(s):null}}function wS(i){var t,n,s;const e=(n=(t=i==null?void 0:i.ast)==null?void 0:t.descriptor)==null?void 0:n.assignments;return Array.isArray(e)?((s=e.find(r=>(r==null?void 0:r.type)==="assignment"&&(r==null?void 0:r.identifier)==="timeCodesPerSecond"))==null?void 0:s.value)??null:null}function PS({document:i,world:e,state:t,dom:n,catalog:s,defaultSourceKey:r,sceneQueue:o,featureFlags:a,quality:c,runtime:l,view:d,getCommands:u=()=>null}={}){const h=new Map,f=new Map,g=()=>t.machines,_=()=>t.machines.map(F=>F.sourceKey).filter(Boolean),m=F=>{var V;const w=F&&typeof F=="object"?F:t.machines.find(ee=>ee.id===F)||null;return w&&(w.name||w.sourceKey&&((V=s.get(w.sourceKey))==null?void 0:V.label)||w.id)||"Machine"},p=(F,w=a.lineLayeringEnabled)=>Jd(Qd(F,w?{}:{cablePathHalfWidthOverride:0,deriveAll:!0}).source);function E(F){if(!(F!=null&&F.sourceText))return!0;try{return F.stage=p(F.sourceText,a.lineLayeringEnabled),F.scenePrimPath=Yu(F.stage),!0}catch(w){return console.error(`hp-sim-3d: unable to bake USDA source for ${F.name||F.id}.`,w),!1}}function S(F){const w=F?s.get(F):null;return w?typeof w.sourceText=="string"?Promise.resolve(w.sourceText):(w.sourcePromise||(w.sourcePromise=AS(w.url).then(V=>(w.sourceText=V,V)).finally(()=>{w.sourcePromise=null})),w.sourcePromise):Promise.resolve(null)}function y(F){const w=i.createElement("span");return w.className="sim-machines-option-color",w.setAttribute("aria-hidden","true"),F?w.style.backgroundColor=F:w.classList.add("sim-machines-option-color--empty"),w}function A(F){var V;const w=Sh(e.getResource("colorTheme"));return(V=TS[F])==null?void 0:V[w.printPalette]}function T(){var w;for(const[V,ee]of f)ee.style.backgroundColor=A(V);const F=e.getResource("machineColors");for(const V of t.machines){const ee=A(V.sourceKey);if(!ee)continue;V.tintColor=ee;const se=F==null?void 0:F.get(V.id);se&&(se.tintColor=ee,se.extrusionColor=ee),(w=c==null?void 0:c.ensureQualityMonitorForMachine)==null||w.call(c,V)}}function C(F,{name:w=null,sourceKey:V=null,sourceUrl:ee=null,sourceText:se=null}={}){var Te;if(!F)return null;if(V){const Se=t.machines.find(Ie=>Ie.sourceKey===V);if(Se)return Se}const X=Yu(F);try{_d(F,{scenePrimPath:X,append:t.machines.length>0})}catch(Se){throw new Error(`Unable to load USDA ${w||V||X}. ${Se.message}`,{cause:Se})}const{tintColor:te,extrusionColor:fe}=RS(F,X),le=A(V)||fe||te,_e={id:`machine-${t.machineIdCounter++}`,stage:F,palette:CS(te),tintColor:le,name:w||null,scenePrimPath:X,sourceKey:V||null,sourceUrl:ee||null,sourceText:typeof se=="string"?se:null};return t.machines.push(_e),(Te=c==null?void 0:c.ensureQualityMonitorForMachine)==null||Te.call(c,_e),b(),_e}function I(){var w,V,ee;if(!n.canvas||t.machines.length===0)return;let F=!0;for(const se of t.machines)E(se)&&(ES(e,se.stage,n.canvas,{append:!F,palette:se.palette||null,scenePrimPath:se.scenePrimPath,namespace:se.id,tintColor:se.tintColor||null,extrusionColor:se.tintColor||null}),F=!1);a.setPhysicsSubstepsState(e.getResource("physicsSubsteps"),{override:!1}),a.syncMotorStrengthState(),a.setLineLayeringEnabledState(a.lineLayeringEnabled,{fromToggle:!0}),(ee=c==null?void 0:c.attachToRemoteSystem)==null||ee.call(c,(V=(w=u())==null?void 0:w.getRemoteSystem)==null?void 0:V.call(w))}async function x({resetView:F=!1}={}){var V,ee,se,X,te,fe,le,_e,Te,Se,Ie,je,ze,O,ut,He,Xe,Ce;const w=u();if(t.machines.length===0){(V=w==null?void 0:w.setReferenceVisibilityForReset)==null||V.call(w),(ee=c==null?void 0:c.clearQualityMonitors)==null||ee.call(c),(se=c==null?void 0:c.updateQualityHudVisibility)==null||se.call(c),(X=d==null?void 0:d.resetForEmptyScene)==null||X.call(d),l.setStageReady(!1),(te=d==null?void 0:d.setSceneControlsEnabled)==null||te.call(d,!1),(fe=w==null?void 0:w.hidePrintStatus)==null||fe.call(w),(le=w==null?void 0:w.stopAndClearWorkers)==null||le.call(w),(_e=w==null?void 0:w.setPrintActive)==null||_e.call(w,!1);return}F&&((Te=d==null?void 0:d.resetViewStateDefaults)==null||Te.call(d)),I(),(Se=d==null?void 0:d.syncCanvasDimensions)==null||Se.call(d),l.setStageReady(!0),(Ie=d==null?void 0:d.setSceneControlsEnabled)==null||Ie.call(d,!0),l.getGameControls()?(je=w==null?void 0:w.handleUserReset)==null||je.call(w):((ze=w==null?void 0:w.stopAndClearWorkers)==null||ze.call(w),(O=w==null?void 0:w.resetJobTracking)==null||O.call(w),(ut=w==null?void 0:w.setPrintActive)==null||ut.call(w,!1),(He=d==null?void 0:d.reapplyViewState)==null||He.call(d,{clearExtrusions:!0}),(Xe=c==null?void 0:c.resetQualityMonitors)==null||Xe.call(c,{keepReference:!0}),(Ce=w==null?void 0:w.setReferenceVisibilityForReset)==null||Ce.call(w))}function v(){if(n.presetMachinesList){n.presetMachinesList.innerHTML="",h.clear(),f.clear();for(const[F,w]of s.entries()){const V=i.createElement("li");V.className="sim-machines-option";const ee=i.createElement("label");ee.className="sim-machines-option-label",ee.dataset.sourceKey=F;const se=i.createElement("input");se.type="checkbox",se.className="sim-machines-checkbox",se.dataset.sourceKey=F,se.value=F;const X=y(A(F)),te=i.createElement("span");te.className="sim-machines-option-text",te.textContent=w.label,ee.append(se,X,te),V.append(ee),n.presetMachinesList.append(V),h.set(F,se),f.set(F,X)}}}function b(){for(const[w,V]of[[n.referenceReplayBtn,"planeATargets"],[n.encoderReplayBtn,"planeAEncoders"]])w&&(w.hidden=!Ta(V,t.lineLayeringEnabled,_()));h.size===0&&v();for(const[w,V]of h.entries())V.checked=t.machines.some(ee=>ee.sourceKey===w);if(n.customMachinesSection&&n.customMachinesList){n.customMachinesList.innerHTML="";const w=t.machines.filter(V=>!V.sourceKey);n.customMachinesSection.classList.toggle("sim-hidden",w.length===0);for(const V of w){const ee=i.createElement("li");ee.className="sim-machines-custom-item";const se=i.createElement("div");se.className="sim-machines-custom-info";const X=i.createElement("span");X.className="sim-machines-custom-name",X.textContent=V.name||"Uploaded scene",X.title=V.sourceUrl||V.name||V.id,se.append(y(V.tintColor),X);const te=i.createElement("button");te.type="button",te.className="sim-tertiary sim-machines-remove",te.textContent="Remove",te.dataset.machineId=V.id,ee.append(se,te),n.customMachinesList.append(ee)}}if(n.machinesRemoveAllBtn){const w=t.machines.length===0;n.machinesRemoveAllBtn.disabled=w,n.machinesRemoveAllBtn.toggleAttribute("aria-disabled",w)}const F=t.machines.map(w=>{var V;return w.name||((V=s.get(w.sourceKey))==null?void 0:V.label)||"Uploaded scene"});n.machinesCurrent&&(n.machinesCurrent.textContent=`: ${F.length===1?F[0]:F.length===0?"none":`${F.length} loaded`}`),n.machinesToggle&&(n.machinesToggle.title=F.length===0?"No machine loaded":`Loaded: ${F.join(", ")}`)}function P(F,w,{label:V,resetView:ee=!1}={}){return o.enqueueSceneChange(async()=>{const se=C(F,w);if(!se)return null;const X=wS(F);if(X){const te=1/X;t.simDtSec==null?t.simDtSec=te:Math.abs(te-t.simDtSec)>1e-6&&console.warn(`hp-sim-3d: USDA ${V} uses timeCodesPerSecond=${X}, which differs from the active simulation. Using existing dt=${t.simDtSec.toFixed(6)}s.`)}return await x({resetView:ee||t.machines.length===1}),se})}async function N(F){if(!F)return null;const w=F.name||"uploaded.usda";let V;try{V=await F.text()}catch(se){return console.error(`hp-sim-3d: failed to read USDA file ${w}:`,se),null}let ee;try{ee=p(V,a.lineLayeringEnabled)}catch(se){return console.error(`hp-sim-3d: unable to bake/parse USDA file ${w}:`,se),null}return P(ee,{name:w,sourceText:V},{label:`file ${w}`})}async function k(F,{resetView:w=!1}={}){const V=F?s.get(F):null;if(!V)return null;const ee=t.machines.find(te=>te.sourceKey===F);if(ee)return ee;let se,X;try{se=await S(F),!Vr(`public/usd_scenes/${F}`,a.lineLayeringEnabled)&&Vr(`public/usd_scenes/${F}`,!1)&&a.setLineLayeringEnabledState(!1),X=p(se,a.lineLayeringEnabled)}catch(te){return console.error(`hp-sim-3d: unable to bake/load USDA preset ${F}.`,te),null}return P(X,{name:V.label,sourceKey:F,sourceUrl:V.url,sourceText:se},{label:`preset ${F}`,resetView:w})}function K(){if(!s.has(r))throw new Error(`hp-sim-3d: default USDA '${r}' is not available.`);return k(r,{resetView:!0})}function Q(F){return o.enqueueSceneChange(async()=>{var ee;const w=t.machines.findIndex(se=>se.id===F);if(w===-1)return;const[V]=t.machines.splice(w,1);(ee=c==null?void 0:c.removeQualityMonitor)==null||ee.call(c,V.id),b(),await x({resetView:t.machines.length===0})})}function J(){return o.enqueueSceneChange(async()=>{var F;t.machines.length!==0&&(t.machines.length=0,(F=c==null?void 0:c.clearQualityMonitors)==null||F.call(c),b(),await x({resetView:!0}))})}function z(){var F,w,V;v(),b(),(F=n.presetMachinesList)==null||F.addEventListener("change",ee=>{var fe;const se=ee.target;if(!(se instanceof HTMLInputElement)||se.type!=="checkbox"||!((fe=se.dataset)!=null&&fe.sourceKey))return;const X=se.dataset.sourceKey;if(se.checked){se.disabled=!0,k(X,{resetView:t.machines.length===0}).catch(le=>{console.error("hp-sim-3d: failed to add USDA preset from catalog.",le),se.checked=!1}).finally(()=>{se.disabled=!1,b()});return}const te=t.machines.find(le=>le.sourceKey===X);te?Q(te.id):b()}),(w=n.customMachinesList)==null||w.addEventListener("click",ee=>{var X,te,fe,le;const se=(le=(fe=(te=(X=ee.target)==null?void 0:X.closest)==null?void 0:te.call(X,"button[data-machine-id]"))==null?void 0:fe.dataset)==null?void 0:le.machineId;se&&(ee.preventDefault(),Q(se))}),(V=n.machinesRemoveAllBtn)==null||V.addEventListener("click",ee=>{ee.preventDefault(),J()})}return{bindUi:z,updatePrintColors:T,loadDefaultMachine:K,addCatalogMachine:k,addUploadedMachine:N,removeMachine:Q,removeAllMachines:J,getMachines:g,getActiveSourceKeys:_,getMachineDisplayName:m,getSimDtSec:()=>t.simDtSec,rebuildScene:I,refreshBakedStages:()=>t.machines.every(E)}}const LS=new Map([["X","A"],["Y","B"],["Z","C"],["U","D"],["V","I"],["W","J"],["A","L"],["B","O"],["E","E"]]);function vd(i,e=0){return e===0?i:`${i}.${e}`}function xd(i){if(i==null)return null;const e=String(i).trim();if(!e)return null;const t=/^(\d+)(?:\.(\d+))?$/.exec(e);return t?{canAddress:Number(t[1]),driver:Number(t[2]??0)}:null}function IS(i,{visibleAxisToSpoolAxis:e=LS}={}){var s;const t=new Map;if(typeof i!="string"||i.length===0)return t;const n=/\b([A-Za-z])\s*([-+]?\d+(?:\.\d+)?(?::[-+]?\d+(?:\.\d+)?)*)/g;for(const r of i.split(/\r?\n/)){const o=((s=r.split(";")[0])==null?void 0:s.trim())||"";if(!/^M584\b/i.test(o))continue;let a=n.exec(o);for(;a;){const c=a[1].toUpperCase(),l=e.get(c);if(l)for(const d of a[2].split(":")){const u=xd(d);u&&Number.isFinite(u.canAddress)&&t.set(vd(u.canAddress,u.driver),l)}a=n.exec(o)}n.lastIndex=0}return t}function DS(i){const e=String(i??"").split(";")[0].trim();if(!/^M569(?![.\d])/i.test(e))return null;const t=/\bS\s*([-+]?\d+)/i.exec(e),n=/\bP\s*(\d+(?:\.\d+)?(?::\d+(?:\.\d+)?)*)/i.exec(e);if(!t||!n)return null;const s=Number(t[1])!==0,r=new Map;for(const o of n[1].split(":")){const a=xd(o);a&&a.canAddress>0&&o.includes(".")&&r.set(vd(a.canAddress,a.driver),s)}return r.size>0?r:null}function NS(i){const e=new Map;if(typeof i!="string")return e;for(const t of i.split(/\r?\n/))for(const[n,s]of DS(t)??[])e.set(n,s);return e}const US="https://github.com/tobbelobb/hp-sim5.git",FS=[".stl",".3mf",".obj"],OS=Object.freeze({nickname:"hp4",name:"Hangprinter version 4",sceneName:null,lineLayering:null,known:!1}),$u="hp-sim-3d.uploadGuideFirmware";function ju(i){var e;return{nickname:i.nicknames[0],name:i.name,sceneName:((e=no[i.scene])==null?void 0:e.name)??i.name,lineLayering:!!i.line_layering,known:!0}}function BS(i,e){return i.known?`Keep ${i.sceneName} selected under Machines and Line Layering ${i.lineLayering?"on":"off"} in Settings, then press Upload File and pick ${e}.`:`Press Upload File and pick ${e}, with the same machine selected under Machines.`}function kS(i){if(typeof i!="string")return null;if(ba(i)===It.GCODE)return"gcode";const e=i.trim().toLowerCase();return FS.some(t=>e.endsWith(t))?"model":null}function zS(i){return/^[\w.,+@%=:-]+$/.test(i)?i:`'${i.replace(/'/g,"'\\''")}'`}function Sd(i,e){const t=i.lastIndexOf(".");return`${t>0?i.slice(0,t):i}${e}`}function HS({firmware:i,gcodeName:e,machine:t}){const n=Sd(e,i==="rrf"?".can":".serial"),s=`~/Downloads/${zS(e)}`,r=i==="rrf"?"python3":".venv/bin/python",o=i==="rrf";return{output:n,steps:[{title:"Install the build tools",once:!0,note:"Shown for Debian and Ubuntu. On Windows, run everything in WSL.",commands:[o?"sudo apt install git cmake build-essential python3":"sudo apt install git build-essential python3-venv python3-dev libffi-dev"]},{title:`Get hp-sim5 and ${o?"ReprapFirmware":"Klipper"}`,once:!0,note:"Already have hp-sim5? Update it with git pull and run the remaining steps there.",commands:[`git clone --depth 1 ${US}`,"cd hp-sim5",o?"git submodule update --init --depth 1 RRF/ReprapFirmware RRF/RRFLibraries RRF/CANlib":"git submodule update --init --depth 1 klipper"]},o?{title:"Build ReprapFirmware for your computer",once:!0,note:"Takes a few minutes the first time.",commands:["cmake -S RRF -B RRF/build","cmake --build RRF/build --target rrf_simulator -j4"]}:{title:"Install Klipper's Python packages",once:!0,commands:["python3 -m venv .venv",".venv/bin/pip install -r klipper/scripts/klippy-requirements.txt"]},{title:`Compile ${e}`,note:t.known?`Writes ${n} next to your G-code. Adjust the path if it isn't in Downloads.`:`Writes ${n} next to your G-code. Your scene isn't in the machine catalogue: swap ${t.nickname} for the closest machine from --list.`,commands:[`${r} scripts/compile_gcode.py ${s} --machine ${t.nickname} --firmware ${i}`]},{title:`Upload ${n}`,note:BS(t,n)}]}}function GS(i){return i.length<=1?i.join(""):`${i.slice(0,-1).join(", ")} and ${i.at(-1)}`}function VS(i,e){return!i.known||e.length===0?null:`${GS(e)} ${e.length===1?"is":"are"} also selected under Machines. An uploaded file drives every selected machine, and these commands fit only ${i.sceneName}, so remove the others before you upload.`}function WS({kind:i,fileName:e,machine:t=null,conflicts:n=[]}){const s=t??OS,r=i==="model"?Sd(e,".gcode"):e,o=i==="model"?{title:`Slice ${e} into G-code`,note:`Use any slicer, such as PrusaSlicer, OrcaSlicer or Cura. Hangprinter measures from the centre of its build plate, so place X0 Y0 at the bed centre. Save the result as ${r} in Downloads, and upload it here too: the app keeps it as a reference path to compare the simulated print against.`}:null,a=Object.fromEntries(["rrf","klipper"].map(l=>{const{output:d,steps:u}=HS({firmware:l,gcodeName:r,machine:s});return[l,{output:d,steps:o?[o,...u]:u}]}));a.rrf.label="ReprapFirmware",a.klipper.label="Klipper";const c=i==="gcode"?{title:"Kept as a reference path",before:`When ${a.rrf.output} or ${a.klipper.output} plays, turn on `,setting:"Show Reference Path",after:` in Settings to compare the print with ${e}. Kept until you reload the page. Arcs (G2/G3) are not drawn, so turn off arc fitting in your slicer for an exact path.`,action:"Draw it now"}:null;return{kind:i,fileName:e,machine:s,mixedMachines:VS(s,n),reference:c,title:i==="model"?"Slice it, then let real firmware plan it":"Let real firmware plan this print",lead:i==="model"?`${e} is a 3D model. The simulator plays what printer firmware sends to the motors, so slice the model into G-code first, then run that through ReprapFirmware or Klipper on your computer.`:`${e} is G-code, which printer firmware turns into motor moves. The simulator plays those moves, so run the G-code through ReprapFirmware or Klipper on your computer first.`,firmwares:a}}function Ye(i,e,t={},...n){const s=i.createElement(e);for(const[r,o]of Object.entries(t))o==null||o===!1||(r==="class"?s.className=o:r==="text"?s.textContent=o:s.setAttribute(r,o===!0?"":o));for(const r of n.flat())r!=null&&s.append(r);return s}const XS={gcode:"M4 5h16M4 10h10M4 15h13M4 20h7",model:"M12 3 4 7.5v9L12 21l8-4.5v-9L12 3Zm0 0v18M4 7.5l8 4.5 8-4.5",reference:"M3 17c3-6 5-6 7-2s4 4 7-3l2-4M17 8h2.5V10.5"};function Zu(i,e){const t=i.createElementNS("http://www.w3.org/2000/svg","svg");t.setAttribute("viewBox","0 0 24 24"),t.setAttribute("aria-hidden","true");const n=i.createElementNS("http://www.w3.org/2000/svg","path");return n.setAttribute("d",XS[e]),t.append(n),t}async function qS(i,e){var t,n;try{return await i.navigator.clipboard.writeText(e),!0}catch{const s=Ye(i.document,"textarea",{class:"upload-guide-copy-buffer","aria-hidden":"true"});s.value=e,i.document.body.append(s),s.select();const r=((n=(t=i.document).execCommand)==null?void 0:n.call(t,"copy"))??!1;return s.remove(),r}}function YS({document:i=globalThis.document,window:e=globalThis.window,dialog:t,onChooseFile:n=()=>{},onPreviewToolpath:s=null}={}){let r=null;function o(){var h;try{return((h=e==null?void 0:e.localStorage)==null?void 0:h.getItem($u))==="klipper"?"klipper":"rrf"}catch{return"rrf"}}function a(h){var f;try{(f=e==null?void 0:e.localStorage)==null||f.setItem($u,h)}catch{}}function c(h){const f=h.join(`
`),g=Ye(i,"button",{type:"button",class:"upload-guide-copy",text:"Copy"});let _=null;return g.addEventListener("click",async()=>{const m=await qS(e,f);g.textContent=m?"Copied":"Select and copy",g.dataset.copied=String(m),clearTimeout(_),_=setTimeout(()=>{g.textContent="Copy",delete g.dataset.copied},1800)}),Ye(i,"div",{class:"upload-guide-code"},Ye(i,"pre",{},Ye(i,"code",{},h.map(m=>Ye(i,"span",{class:"upload-guide-command",text:m})))),g)}function l(h){return Ye(i,"ol",{class:"upload-guide-steps"},h.map(f=>Ye(i,"li",{},Ye(i,"div",{class:"upload-guide-step-title"},Ye(i,"span",{text:f.title}),f.once?Ye(i,"span",{class:"upload-guide-once",text:"once"}):null),f.note?Ye(i,"p",{class:"upload-guide-note",text:f.note}):null,f.commands?c(f.commands):null)))}function d(h,f){const g=Ye(i,"div",{class:"upload-guide-tabs",role:"tablist","aria-label":"Firmware"}),_=[],m=Ye(i,"button",{type:"button",class:"upload-guide-primary"});function p(A,{focus:T=!1}={}){for(const C of g.children){const I=C.dataset.firmware===A;C.setAttribute("aria-selected",String(I)),C.tabIndex=I?0:-1,I&&T&&C.focus()}for(const C of _)C.hidden=C.dataset.firmware!==A;m.textContent=`Upload ${h.firmwares[A].output}…`,a(A)}for(const[A,T]of Object.entries(h.firmwares)){const C=`uploadGuideTab-${A}`,I=`uploadGuidePanel-${A}`,x=Ye(i,"button",{type:"button",role:"tab",id:C,"aria-controls":I,class:"upload-guide-tab","data-firmware":A},Ye(i,"span",{text:T.label}),Ye(i,"span",{class:"upload-guide-tab-ext",text:T.output.slice(T.output.lastIndexOf("."))}));x.addEventListener("click",()=>p(A)),g.append(x),_.push(Ye(i,"div",{role:"tabpanel",id:I,"aria-labelledby":C,"data-firmware":A},l(T.steps)))}g.addEventListener("keydown",A=>{var x,v;if(!["ArrowLeft","ArrowRight","Home","End"].includes(A.key))return;A.preventDefault();const T=Object.keys(h.firmwares),C=T.indexOf((v=(x=i.activeElement)==null?void 0:x.dataset)==null?void 0:v.firmware),I=A.key==="Home"?0:A.key==="End"?T.length-1:(C+(A.key==="ArrowRight"?1:-1)+T.length)%T.length;p(T[I],{focus:!0})}),m.addEventListener("click",()=>{t.close(),n()});const E=Ye(i,"button",{type:"button",class:"upload-guide-close","aria-label":"Close",text:"×"});E.addEventListener("click",()=>t.close());const S=Ye(i,"footer",{class:"upload-guide-footer"},m);let y=null;if(h.reference){const{title:A,before:T,setting:C,after:I,action:x}=h.reference,v=s?Ye(i,"button",{type:"button",class:"upload-guide-secondary",text:x,title:"Close this guide and draw the G-code path in the scene. This resets a running print."}):null;v==null||v.addEventListener("click",()=>{t.close(),s(r.file)}),y=Ye(i,"section",{class:"upload-guide-reference","aria-label":A},Ye(i,"div",{class:"upload-guide-reference-icon"},Zu(i,"reference")),Ye(i,"div",{class:"upload-guide-reference-text"},Ye(i,"p",{class:"upload-guide-reference-title",text:A}),Ye(i,"p",{},T,Ye(i,"strong",{text:C}),I)),v)}t.replaceChildren(Ye(i,"header",{class:"upload-guide-header"},Ye(i,"div",{class:"upload-guide-icon"},Zu(i,h.kind)),Ye(i,"div",{class:"upload-guide-heading"},Ye(i,"p",{class:"upload-guide-file",text:h.fileName}),Ye(i,"h2",{id:"uploadGuideTitle",text:h.title})),E),Ye(i,"div",{class:"upload-guide-body"},Ye(i,"p",{class:"upload-guide-lead",id:"uploadGuideLead",text:h.lead}),y,Ye(i,"p",{class:"upload-guide-machine"},Ye(i,"span",{text:"Commands are for "}),Ye(i,"strong",{text:h.machine.name}),Ye(i,"code",{text:h.machine.nickname})),h.mixedMachines?Ye(i,"p",{class:"upload-guide-warning",role:"note",text:h.mixedMachines}):null,g,_),S),p(f)}function u({kind:h,file:f,machine:g=null,conflicts:_=[]}){var m,p;t&&(r={file:f},d(WS({kind:h,fileName:(f==null?void 0:f.name)||"print.gcode",machine:g,conflicts:_}),o()),t.open&&t.close(),t.showModal(),t.tabIndex=-1,t.focus(),(p=(m=t.querySelector(".upload-guide-body"))==null?void 0:m.scrollTo)==null||p.call(m,0,0))}return t==null||t.addEventListener("click",h=>{h.target===t&&t.close()}),{show:u,isOpen:()=>!!(t!=null&&t.open)}}const $S=1e4;function jS(i){return i?typeof i.label=="string"&&i.label.trim().length>0?i.label:typeof i.name=="string"&&i.name.trim().length>0?i.name:typeof i.key=="string"&&i.key.trim().length>0?i.key:"Program":"Unknown Job"}function ZS({window:i,world:e,state:t,dom:n,machines:s,inspectionTools:r,workers:o,quality:a,runtime:c,view:l,uploadPresetConfig:d}={}){let u=0,h=null,f=null,g=null;function _(){return e.systems.find(q=>q instanceof Vs)||null}function m(q){n.printStatusEl&&(n.printStatusEl.textContent=q,n.printStatusEl.classList.remove("sim-hidden"))}function p(){n.printStatusEl&&(n.printStatusEl.textContent="",n.printStatusEl.classList.add("sim-hidden"))}function E(){var L,M;if(!n.asapProgress)return;const q=((L=e.getResource("researchClock"))==null?void 0:L.time)??0,ae=t.activeJobId!=null?(M=a==null?void 0:a.getPrintProgress)==null?void 0:M.call(a):null;let ve=`${q.toFixed(1)} s simulated`;if(Number.isFinite(ae)){const Y=Math.min(99,Math.floor(ae*100));n.asapProgress.value=Y,ve=`${Y}% · ${ve}`}else n.asapProgress.removeAttribute("value");n.asapDetail.textContent=ve}function S(){var q;(q=l==null?void 0:l.setButtonDisabled)==null||q.call(l,n.finishAsapBtn,!t.printActive||!!h)}function y(q){var ae;t.printActive=!!q,(ae=l==null?void 0:l.updatePrintingState)==null||ae.call(l),t.printActive||p(),S()}function A(){return!!t.printActive}function T(q=null){t.jobSequenceCounter+=1,t.activeJobId=t.jobSequenceCounter,t.currentJobDescriptor=q?{...q}:null}function C(){t.activeJobId=null,t.currentJobDescriptor=null}function I(){var ae;const q=(ae=a==null?void 0:a.runFinalQualityChecks)==null?void 0:ae.call(a,{activeJobId:t.activeJobId,lastRecordedJobId:t.lastRecordedJobId,currentJobDescriptor:t.currentJobDescriptor});return t.activeJobId!=null&&(t.lastRecordedJobId=t.activeJobId),C(),q}function x(){var q;(q=_())==null||q.setStreams(),y(!1),I()}function v(){He(),u++,o.stopAndClearWorkers()}function b(){v(),y(!1),C()}function P(){var ae;const q=e.getResource("pauseState");q&&!q.paused&&(g=q,c.getGameControls().pause()),(ae=_())==null||ae.pauseWorkers()}function N(q){if(q!==(f!==null)){if(q){f=performance.now(),P();return}h&&(h.deadline+=performance.now()-f,h.pollStopped&&(h.pollStopped=!1,h.channel.port2.postMessage(null))),f=null,g&&g===e.getResource("pauseState")&&c.resume(),g=null}}function k(){var q;(q=r==null?void 0:r.setVisibility)==null||q.call(r,!1)}function K(){var q,ae,ve,L,M,Y,D;return g=null,u++,!c.getGameControls()||s.getMachines().length===0||(y(!1),v(),C(),c.reset({autoPause:!0}),il(e,!1),c.setTimeScale(1),(q=l==null?void 0:l.resetViewStateDefaults)==null||q.call(l),(ae=l==null?void 0:l.setNavigationCursorActive)==null||ae.call(l,!1),(ve=l==null?void 0:l.resetCanvasTapTracking)==null||ve.call(l),(L=l==null?void 0:l.setPanMode)==null||L.call(l,!1),(M=l==null?void 0:l.reapplyViewState)==null||M.call(l,{clearExtrusions:!0}),(Y=a==null?void 0:a.resetQualityMonitors)==null||Y.call(a,{keepReference:!0}),(D=r==null?void 0:r.setVisibility)==null||D.call(r,!1),t.currentPresetKey=lh),!0}function Q(){t.printActive&&K()}function J(q,ae=null){var Y,D;if(!_())return!1;const L=q.map(H=>H.worker);o.stopInactiveWorkers(L),o.resetRemoteQueue(q);for(const H of L){try{H.postMessage({type:"resume"})}catch(U){console.warn("hp-sim-3d: unable to resume worker before starting job.",U)}H.postMessage({type:"set_speed_scale",value:t.currentTimeScale})}c.getGameControls()&&(c.reset({autoPause:!1}),(Y=l==null?void 0:l.reapplyViewState)==null||Y.call(l,{clearExtrusions:!0})),il(e,!!(ae!=null&&ae.kinematicMotors));const M=e.getResource("renderSystem");return M&&(M.positionTraceEntity=null),(D=a==null?void 0:a.resetQualityMonitors)==null||D.call(a,{keepReference:!0}),y(!0),p(),C(),T(ae),f!==null&&P(),!0}function z(){for(const q of s.getActiveSourceKeys()){const ae=qr(q,t.lineLayeringEnabled===!0);if(ae)return ae.rrf_config}return null}async function F(q){try{const ae=await fetch(va(q));if(!ae.ok)throw new Error(`HTTP ${ae.status}`);const ve=await ae.text(),L=IS(ve);if(L.size===0)throw new Error("config maps no motor drivers");return{driverToAxis:Array.from(L.entries()),driverDirections:Array.from(NS(ve).entries())}}catch(ae){return console.error(`hp-sim-3d: unable to load firmware config ${q}; stopping the job.`,ae),null}}function w(){Q();const q=++u;return()=>q===u}let V=null;async function ee(q,ae=w()){var D,H;(D=r==null?void 0:r.setSegments)==null||D.call(r,null),V=u;const[,ve]=await Promise.all([(async()=>q.loadReference())().catch(U=>{console.warn(`hp-sim-3d: unable to load the reference path for ${q.descriptor.label}.`,U)}),Promise.all(q.streams.map(({rrfConfig:U})=>U?F(U):void 0))]);if(!ae())return!1;if(V=null,ve.includes(null))return b(),!1;const L=q.createWorkers(q.streams.length),M=q.streams.map((U,re)=>({...U,worker:L[re]}));if(!J(M,q.descriptor))return!1;(H=q.onStart)==null||H.call(q);const Y=o.getSimDtSec();return M.forEach((U,re)=>{const{worker:ce}=U;Y!=null&&ce.postMessage({type:"set_dt",dt:Y}),ve[re]&&ce.postMessage({type:"set_driver_to_axis",...ve[re]}),ce.postMessage(q.playMessage(U))}),!0}async function se(q){var D;if(!c.isStageReady())return;const ae=op(q,t.lineLayeringEnabled,s.getMachines());if(ae.length===0){console.warn("hp-sim-3d: unknown preset",q);return}const[{referencePresetKey:ve,preserveTiming:L,kinematicMotors:M,traceEntity:Y}]=ae;await ee({descriptor:{type:"preset",key:q,label:((D=Ea[ve])==null?void 0:D.label)||q,kinematicMotors:!!M},streams:ae,loadReference:()=>{var H;return(H=r==null?void 0:r.loadForPreset)==null?void 0:H.call(r,ve,{setActive:!0,makeVisible:L})},createWorkers:H=>o.ensureRrfWorkers(H),onStart:()=>{t.currentPresetKey=ve,Y&&X(Y)},playMessage:H=>{const U=va(H.path);return console.info(`hp-sim-3d: ${ap(q)} selected file`,cp(U)),{type:"filename_fetch",filename:U,preserveTiming:H.preserveTiming}}})}function X(q){var L;const ae=e.getResource("renderSystem"),ve=e.query([$t]).find(M=>e.getComponent(M,$t).name===q);ae&&ve!=null&&(ae.positionTraceEntity=ve,ae.clearPositionTracePoints(),ae.setPositionTraceEnabled(!0),(L=r==null?void 0:r.updatePositionTraceToggleUI)==null||L.call(r))}async function te(q,ae=null){if(!q)return;const ve=ae??ba(q.name);if(ve===It.USD_STAGE){w(),await s.addUploadedMachine(q);return}if(!c.isStageReady()){console.warn("hp-sim-3d: unable to queue print job because no scene is loaded.");return}if(!hl(ve)&&!dl(ve)){console.warn("hp-sim-3d: unsupported upload format",(q==null?void 0:q.name)||"unknown");return}await ee({descriptor:{type:"upload",name:(q==null?void 0:q.name)||"Uploaded File",label:(q==null?void 0:q.name)||"Uploaded File",format:ve},streams:[{machineIds:null,rrfConfig:dl(ve)?z():null}],loadReference:()=>Ie(q),createWorkers:()=>hl(ve)?[o.ensureKlipperMcuCommandPlayerWorker()]:o.ensureRrfWorkers(1),playMessage:()=>({type:"filename_upload",filename:q,format:ve})})}function fe(q){if(!(q!=null&&q.name))return null;const ae=q.name.trim(),ve=ae.includes(".")?ae.slice(ae.lastIndexOf(".")).toLowerCase():"";if(!d.extensionSet.has(ve))return null;const L=ae.toLowerCase();for(const M of d.presets)if(M!=null&&M.substring&&(M!=null&&M.presetKey)&&L.includes(M.substring.toLowerCase()))return M.presetKey;return null}function le(){var Y,D,H;const q=t.lineLayeringEnabled===!0,ve=(((Y=s.getMachines)==null?void 0:Y.call(s))??s.getActiveSourceKeys().map(U=>({sourceKey:U}))).map(U=>({machine:U,entry:U.sourceKey?qr(U.sourceKey,q):null})),L=(D=ve.find(({entry:U})=>U))==null?void 0:D.entry;if(!L)return{machine:null,conflicts:[]};const M=new Set;for(const{machine:U,entry:re}of ve){if((re==null?void 0:re.rrf_config)===L.rrf_config&&(re==null?void 0:re.klipper_config)===L.klipper_config)continue;const ce=((H=s.getMachineDisplayName)==null?void 0:H.call(s,U))??U.name;M.add(re?ju(re).sceneName:ce||"an uploaded scene")}return{machine:ju(L),conflicts:[...M]}}async function _e(q){var ae;w(),await((ae=r==null?void 0:r.loadFromFile)==null?void 0:ae.call(r,q,{setActive:!0,makeVisible:!0}))}const Te=new Map;function Se(q){var ae;Te.delete(q.name),Te.set(q.name,q),(ae=r==null?void 0:r.loadFromFile)==null||ae.call(r,q,{setActive:!t.printActive&&V!==u}).catch(ve=>{console.warn("hp-sim-3d: unable to keep the G-code as a reference path.",ve)})}async function Ie(q){var L,M;if(!d)return;const ae=pf(q.name,Te.keys(),d.extensionSet);if(ae){console.log(`hp-sim-3d: upload "${q.name}" matched uploaded G-code "${ae}".`),await((L=r==null?void 0:r.loadFromFile)==null?void 0:L.call(r,Te.get(ae),{setActive:!0}));return}const ve=fe(q);if(ve){const Y=Ea[ve],D=(Y==null?void 0:Y.label)||ve;console.log(`hp-sim-3d: upload "${q.name}" matched preset "${ve}" (${D}).`),await((M=r==null?void 0:r.loadForPreset)==null?void 0:M.call(r,ve,{setActive:!0}))}}const je=n.uploadGuide?YS({document:n.uploadGuide.ownerDocument,window:i,dialog:n.uploadGuide,onChooseFile:()=>{var q;return(q=n.gcodeInput)==null?void 0:q.click()},onPreviewToolpath:q=>_e(q).catch(ae=>{console.error("hp-sim-3d: unable to draw the G-code toolpath.",ae)})}):null;async function ze(q){if(!q)return;const ae=kS(q.name);if(ae){ae==="gcode"&&Se(q),je?je.show({kind:ae,file:q,...le()}):console.warn(`hp-sim-3d: ${q.name} must be compiled with scripts/compile_gcode.py before upload.`);return}await te(q,ba(q.name))}function O(q,{show:ae=!1}={}){var L;t.speedStatusArmed=ae||t.speedStatusArmed;const ve=c.setTimeScale(q);return o.applyTimeScale(ve),t.speedStatusArmed&&((L=l==null?void 0:l.showSpeedStatus)==null||L.call(l,ve)),ve}function ut(q){var ae;o.applyTimeScale(q),t.speedStatusArmed&&((ae=l==null?void 0:l.showSpeedStatus)==null||ae.call(l,q))}function He(){var ve,L,M,Y,D,H,U;if(!h)return;h.channel.port1.close(),h.channel.port2.close();const q=e.getResource("renderSystem"),ae=e.getResource("pauseState");ae!=null&&typeof h.previousPauseState=="boolean"&&(ae.paused=h.previousPauseState),c.setRenderEveryNth(null),c.setAsapPlayback(!1),h.renderSuspended&&((ve=q==null?void 0:q.setDrawingSuspended)==null||ve.call(q,!1),(L=q==null?void 0:q.update)==null||L.call(q,e,0)),h.prevPauseDisabled!==null&&((M=l==null?void 0:l.setButtonDisabled)==null||M.call(l,n.pauseBtn,h.prevPauseDisabled)),n.qualityToggle&&(n.qualityToggle.disabled=!!h.previousQualityToggleDisabled,n.qualityToggle.toggleAttribute("aria-disabled",n.qualityToggle.disabled),h.previousQualityToggleChecked!=null&&(n.qualityToggle.checked=h.previousQualityToggleChecked)),h.previousQualityEnabled!==null&&((Y=a==null?void 0:a.setQualityEnabledState)==null||Y.call(a,h.previousQualityEnabled),h.previousQualityEnabled?(D=a==null?void 0:a.refreshAllQualityMonitors)==null||D.call(a,!0):(H=a==null?void 0:a.updateQualityHudVisibility)==null||H.call(a)),h.previousTimeScale!=null&&(t.speedStatusArmed=!1,O(h.previousTimeScale)),(U=n.asapStatusEl)==null||U.classList.add("sim-hidden"),h=null,S()}function Xe(){var U,re,ce,pe,W,$;if(h||!t.printActive)return;const q=_();if(!q)return console.warn("hp-sim-3d: Finish ASAP requested but remote system is unavailable."),null;const ae=e.getResource("pauseState"),ve={channel:new MessageChannel,deadline:performance.now()+10*60*1e3,pollStopped:!1,previousTimeScale:c.getTimeScale(),previousQualityEnabled:(a==null?void 0:a.enabled)??!1,previousQualityToggleDisabled:(U=n.qualityToggle)==null?void 0:U.disabled,previousQualityToggleChecked:(re=n.qualityToggle)==null?void 0:re.checked,previousPauseState:ae==null?void 0:ae.paused,prevPauseDisabled:((ce=n.pauseBtn)==null?void 0:ce.disabled)??null};h=ve,ae&&(ae.paused=!1),(pe=l==null?void 0:l.setButtonDisabled)==null||pe.call(l,n.pauseBtn,!0),E(),(W=n.asapStatusEl)==null||W.classList.remove("sim-hidden"),($=a==null?void 0:a.setQualityEnabledState)==null||$.call(a,!1),n.qualityToggle&&(n.qualityToggle.checked=!1,n.qualityToggle.disabled=!0,n.qualityToggle.setAttribute("aria-disabled","true"));const L=e.getResource("renderSystem");L!=null&&L.setDrawingSuspended&&(L.setDrawingSuspended(!0),h.renderSuspended=!0);const M=Math.min(512,Math.max(256,Math.max(1,h.previousTimeScale||1)*8));t.speedStatusArmed=!1,O(M),c.setRenderEveryNth(Number.POSITIVE_INFINITY),S();const Y=t.activeJobId,D=Y==null?null:()=>t.activeJobId!==Y;let H=0;ve.channel.port1.onmessage=()=>{if(h!==ve)return;if(f!==null){ve.pollStopped=!0;return}const oe=c.takeAsapError(),xe=performance.now();if(oe)console.error("hp-sim-3d: Finish ASAP failed.",oe);else if(xe>=ve.deadline)console.warn("hp-sim-3d: Finish ASAP exceeded expected duration; returning to linear playback.");else if(_()===q&&!(D?D():q.isDrained())){xe>=H&&(E(),H=xe+100),ve.channel.port2.postMessage(null);return}He()};try{c.setAsapPlayback(!0,{until:D}),ve.channel.port2.postMessage(null)}catch(oe){console.error("hp-sim-3d: Finish ASAP failed.",oe),He()}}function Ce(q){const ae=_();if(!ae||!Array.isArray(q)||q.length===0)return"not_ready";if(ae.hasActiveFileJob())return console.warn("hp-sim-3d: external commands rejected while a file job owns playback."),"rejected";for(const ve of q)ae.addCommand(ve);return y(!0),"accepted"}function qe(){var q,ae,ve,L,M,Y,D,H,U,re,ce;(q=n.referenceReplayBtn)==null||q.addEventListener("click",()=>se("planeATargets")),(ae=n.encoderReplayBtn)==null||ae.addEventListener("click",()=>se("planeAEncoders")),(ve=n.printLogoBtn)==null||ve.addEventListener("click",()=>se("hangprinterLogo")),(L=n.printSquareBtn)==null||L.addEventListener("click",()=>se("straightMoves")),n.uploadBtn&&n.gcodeInput&&(n.uploadBtn.addEventListener("click",()=>n.gcodeInput.click()),n.gcodeInput.addEventListener("change",pe=>{var $;const W=($=pe.target.files)==null?void 0:$[0];W&&(ze(W).catch(oe=>{console.error("hp-sim-3d: upload handling failed.",oe)}),n.gcodeInput.value="")})),(M=n.resetBtn)==null||M.addEventListener("click",pe=>{pe.preventDefault(),pe.stopImmediatePropagation(),K()},{capture:!0}),(Y=n.finishAsapBtn)==null||Y.addEventListener("click",pe=>{pe.preventDefault(),Xe()}),(D=n.cancelAsapBtn)==null||D.addEventListener("click",He),(H=n.speedSlowerBtn)==null||H.addEventListener("click",pe=>{var xe,be,me;if(pe.preventDefault(),!c.isStageReady()||!((xe=c.getGameControls())!=null&&xe.setTimeScale))return;t.speedStatusArmed=!0;const W=c.getGameControls(),$=(be=W.getAchievedTimeScale)==null?void 0:be.call(W),oe=(me=W.isAtMaxSpeed)!=null&&me.call(W)&&$>0?2**Math.floor(Math.log2($)):c.getTimeScale()/2;O(oe,{show:!0})}),(U=n.speedFasterBtn)==null||U.addEventListener("click",pe=>{var $,oe,xe;if(pe.preventDefault(),!c.isStageReady()||!(($=c.getGameControls())!=null&&$.setTimeScale))return;t.speedStatusArmed=!0;const W=(xe=(oe=c.getGameControls()).isAtMaxSpeed)==null?void 0:xe.call(oe);O(W?c.getTimeScale():Math.min($S,c.getTimeScale()*2),{show:!0})}),y(!1),S(),(re=a==null?void 0:a.updateQualityHistoryUI)==null||re.call(a),(ce=n.qualityHistoryToggleBtn)==null||ce.addEventListener("click",pe=>{var W;pe.preventDefault(),(W=a==null?void 0:a.toggleQualityHistory)==null||W.call(a)})}return{bindUi:qe,runPreset:se,handleUpload:ze,previewToolpath:_e,queueCommandFile:te,resolveGuideMachines:le,stopAndClearWorkers:v,beginJob:T,finishJob:x,resetJobTracking:C,setPrintActive:y,isPrintActive:A,isFinishAsapActive:()=>!!h,setSuspended:N,handleUserReset:K,hidePrintStatus:p,showPrintStatus:m,updateFinishAsapButtonState:S,handleWorkerError:b,handleRuntimeTimeScaleChange:ut,applyTimeScaleChange:O,getRemoteSystem:_,pushExternalCommands:Ce,setReferenceVisibilityForReset:k,getJobLabel:()=>jS(t.currentJobDescriptor)}}function KS(i,e){const t=new Set;for(const n of i.query([vt])){const{centerSources:s}=i.getComponent(n,vt);for(const r of Object.values(s))for(const o of r)t.add(e(o))}return t}function JS(i,e,t){const n=e!==t,s=Math.max(0,i.constraintForceMagnitude,i.transferredConstraintForceMagnitude),r={distal:n,tension_n:s};if(n){const o=i.attachmentPointB_world.clone().subtract(i.attachmentPointA_world);o.lengthSq()>0&&(o.normalize().scale(e?1:-1),r.pull_unit_xyz=[o.x,o.y,o.z])}return r}function QS(i,e){var r;const t=o=>{var a;return((a=i.getComponent(o,Ki))==null?void 0:a.bodyEntity)??o},n=KS(i,t),s=o=>i.getComponent(o,Vt);for(const o of i.query([vn])){const a=i.getComponent(o,vn),c=a.jointEntities;if(!c.length)continue;const l=s(c[0]).entityA,d=s(c.at(-1)).entityB,u=[...new Set([l,d])].filter(h=>e.has(h));if(u.length)for(const h of c){const f=s(h),g=JS(f,n.has(t(f.entityA)),n.has(t(f.entityB)));for(const _ of u){const m=_===l&&h===c[0]||_===d&&h===c.at(-1),p=m?(r=a.stored)==null?void 0:r[h===c[0]&&_===l?0:c.length]:void 0;e.get(_).strands.push({path:o,segment:h,proximal:m,...g,...Number.isFinite(p)&&{drum_stored_rest_m:p}})}}}}function eM(i,e,t,n){if(!(t!=null&&t.length)||!(n!=null&&n.step)||!Number.isFinite(n.time)||i.getResource("kinematicMotors")===!0)return;const s=new Map;for(const r of new Set(t)){const o=e==null?void 0:e[r];for(const a of Array.isArray(o)?o:[o]){const c=i.getComponent(a,xt);c&&s.set(a,{axis:r,entity:a,commanded_torque_nm:c.torqueMode?c.targetTorque:null,realized_motor_torque_nm:c.driveTorque,strands:[]})}}if(s.size)return QS(i,s),{version:1,source:"simulator",clock:n.source??"simulation",generation:n.generation,step:n.step,time_ms:n.time*1e3,motors:[...s.values()]}}const di=Symbol("anonymous");function ma(i){const e=typeof i=="string"?/^(.+):(\d+)$/.exec(i):null;return e?{sender:e[1],n:Number(e[2])}:null}function tM({getContext:i,notify:e,newSessionsRebase:t=()=>!1}){let n=null,s=null;const r=new Set,o=new Map;function a(f,{invalid:g=null,originPending:_=t(),resetApplied:m}={}){const{remote:p,epoch:E}=i(),S={id:f,invalid:g,context:{remote:p,epoch:E},originPending:_,resetApplied:m};if(f===di)s=S;else{n&&r.add(n.id),n=S;const y=ma(f);y&&o.set(y.sender,Math.max(y.n,o.get(y.sender)??0))}return S}function c(f){return f===di?s:(n==null?void 0:n.id)===f?n:null}function l(f){if(f===di)return null;if(r.has(f))return"session_superseded";const g=ma(f);return g?g.n===1&&!o.has(g.sender)&&!n?null:"session_not_established":"session_required"}function d(f){const g=i();return f.context.remote===g.remote&&f.context.epoch===g.epoch}function u(f,g,_,m="motion_session_invalidated",p={}){f.invalid||(f.invalid=g,e({type:m,reason:g,session:_==null?void 0:_.session,...p}))}const h=f=>(f==null?void 0:f.session)??di;return{admit(f){const g=h(f);let _=c(g);if(!_){const m=l(g);if(m)return e({type:"motion_session_invalidated",reason:m,session:f==null?void 0:f.session}),null;_=a(g)}return!_.invalid&&!d(_)&&u(_,"world_or_ownership_changed",f),_.invalid?null:_},invalidate:u,connectionLost(){n&&!n.invalid&&(n.invalid="connection_lost")},refusal(f){const g=h(f),_=c(g);return _?_.invalid:l(g)},rebind(f,g){if(f===c(f.id)&&!f.invalid){const{remote:_,epoch:m}=i();f.context={remote:_,epoch:m},f.originPending||(f.origin=g),f.originPending=!0}},resetPlan(f){const g=h(f);if(g!==di&&(n==null?void 0:n.id)===g&&n.resetApplied!==void 0)return n.resetApplied?"repeat":"reset_refused";if(r.has(g)||g!==di&&(n==null?void 0:n.id)===g)return"session_superseded";if(g===di)return"apply";const _=ma(g);return _?_.n>(o.get(_.sender)??0)?"apply":"session_superseded":"session_required"},reset(f,{applied:g,originPending:_}){return a(h(f),{invalid:g?null:"reset_refused",originPending:_||t(),resetApplied:g})}}}function nM(i){if(!i||typeof i!="string")return null;const e=i.trim();return e?e.startsWith("ws://")||e.startsWith("wss://")?e:`ws://${e.replace(/^\/+/,"")}`:null}function iM({url:i,WebSocketCtor:e=globalThis.WebSocket,onPayload:t,onOpen:n,onClose:s,logger:r=console,reconnectDelayMs:o=5e3,logEveryAttempts:a=10}={}){let c=null,l=!1,d=null,u=0;function h(){d&&(clearTimeout(d),d=null)}function f(m=""){if(!i||!e||c||l||d)return;const p=Math.max(1,u);if(p%a===0){const E=m?` (${m})`:"";r.log(`hp-sim-3d: tried external G-code stream ${p} times${E}. Continuing to retry every ${Math.round(o)}ms`)}d=setTimeout(()=>{d=null,_()},o)}function g(m){return!c||typeof c.send!="function"||e&&c.readyState!==e.OPEN?!1:(c.send(typeof m=="string"?m:JSON.stringify(m)),!0)}function _(){if(!(!i||c||l||!e)){h(),l=!0,u+=1;try{c=new e(i)}catch{c=null,l=!1,f("failed to open");return}c.addEventListener("open",()=>{l=!1;const m=u;u=0,m>1?r.log(`hp-sim-3d: external G-code stream connected after ${m} attempts:`,i):r.log("hp-sim-3d: external G-code stream connected:",i),n==null||n()}),c.addEventListener("message",m=>{try{const p=typeof m.data=="string"?JSON.parse(m.data):m.data;t==null||t(p)}catch(p){r.warn("hp-sim-3d: failed to process external G-code payload.",p)}}),c.addEventListener("close",()=>{c=null,l=!1,s==null||s(),f("connection closed")}),c.addEventListener("error",()=>{try{c==null||c.close()}catch{}})}}return{connect:_,send:g,get socket(){return c},get connecting(){return l}}}function sM({world:i,url:e,commands:t,runtime:n,inspectionTools:s,featureFlags:r,machines:o,WebSocketCtor:a=globalThis.WebSocket,logger:c=console}={}){var z,F;const l=((F=(z=globalThis.crypto)==null?void 0:z.randomUUID)==null?void 0:F.call(z))??Math.random().toString(36).slice(2);let d=null,u=null,h=null,f=null,g=null,_=!1;function m(w,V){const ee=i.getResource("flightRecorder");if(!(!ee||ee.error))try{ee.recordEvent(w,V)}catch(se){c.warn("hp-sim-3d: flight recorder event failed:",se)}}function p(){var w;return((w=t==null?void 0:t.getRemoteSystem)==null?void 0:w.call(t))||null}function E(w){var ee;const V={...w,receiver:l};g==null||g.push(V),(ee=d==null?void 0:d.send)==null||ee.call(d,V)}function S(w,V){const ee=g;g=w;try{return V()}finally{g=ee}}const y=tM({getContext(){const w=p();return{remote:w,epoch:w==null?void 0:w.originEpoch}},notify:E,newSessionsRebase:()=>_});function A(w){const V=[],ee=()=>S(V,()=>w(V)),se=f?f.then(ee):ee();if(typeof(se==null?void 0:se.then)!="function")return Promise.resolve(V);const X=se.catch(te=>c.warn("hp-sim-3d: external payload failed:",te));return f=X,X.then(()=>{f===X&&(f=null)}),X.then(()=>V)}function T(w,V){var te,fe;if(w.length===0)return;const ee=y.admit(V);if(!ee)return;const se=ee.originPending?[{type:"Rebase reference",...ee.origin}].concat(w):w,X=(te=t==null?void 0:t.pushExternalCommands)==null?void 0:te.call(t,se);if(!X||X==="rejected"||X==="not_ready"){const le=X==="rejected"?"file_job_owns_playback":"simulator_not_ready";y.invalidate(ee,le,V,"commands_rejected",{count:w.length});return}ee.originPending=!1,(fe=n==null?void 0:n.resume)==null||fe.call(n)}function C(w=[]){if(!Array.isArray(w)||w.length===0)return[];const V=p();if(!V)return[];if(typeof V._ensureAxisMapping=="function")try{V._ensureAxisMapping(i)}catch{}return w.map(ee=>{const se=V.axisToEntity?V.axisToEntity[ee]:null,X=Array.isArray(se)?se:se!=null?[se]:[];for(const te of X){const fe=i.getComponent(te,Mc);if(fe&&Number.isFinite(fe.angle))return fe.angle*(180/Math.PI)}return null})}function I(w){var te,fe,le,_e,Te,Se,Ie;const{requestId:V,axes:ee}=w,se=y.admit(w)?null:y.refusal(w),X={type:"encoder_response",requestId:V,axes:ee,anglesDeg:C(ee),forceObservation:se?void 0:eM(i,(te=p())==null?void 0:te.axisToEntity,ee,i.getResource("researchClock")),session:w.session,...se?{sessionError:se}:{},simulationSettings:{closedLoopMotorsEnabled:i.getResource("closedLoopMotorsEnabled")===!0,physicsSubsteps:i.getResource("physicsSubsteps")??1,lineLayeringEnabled:i.getResource("enableLayering")===!0,recording:((le=(fe=i.getResource("flightRecorder"))==null?void 0:fe.socket)==null?void 0:le.readyState)===1,recordingError:u,settingsError:h,machineType:((_e=o==null?void 0:o.getMachines)==null?void 0:_e.call(o).length)===1?(Te=no[`public/usd_scenes/${o.getMachines()[0].sourceKey}`])==null?void 0:Te.machine_type:void 0},simulationClock:{time_ms:(((Se=i.getResource("researchClock"))==null?void 0:Se.time)??0)*1e3,generation:i.getResource("sceneGeneration")||0,wall_time_ms:Date.now(),source:((Ie=i.getResource("researchClock"))==null?void 0:Ie.source)||"browser.researchClock"}};ee.length&&m("encoder_response_sent",X),E(X)}function x(w){var ee;h=null;let V=!1;if(typeof w.lineLayeringEnabled=="boolean")if(r){const se=r.lineLayeringEnabled!==w.lineLayeringEnabled;if(r.setLineLayeringEnabledState(w.lineLayeringEnabled)===!1)return h="Line Layering cannot change while Finish ASAP is active.",V;se&&((ee=t==null?void 0:t.handleUserReset)==null||ee.call(t),V=!0)}else xh(i,w.lineLayeringEnabled);try{w.physicsSubsteps!==void 0&&(r?r.setPhysicsSubstepsState(w.physicsSubsteps):Tc(i,w.physicsSubsteps))}catch(se){return h=se.message,V}return typeof w.closedLoopMotorsEnabled=="boolean"&&(r?r.setClosedLoopMotorsEnabledState(w.closedLoopMotorsEnabled):yh(i,w.closedLoopMotorsEnabled)),m("simulation_settings_applied",w),V}async function v(w){var se;const V=(se=oh(w))==null?void 0:se.scene.split("/").pop();if(!V||!o)throw new Error(`Unsupported simulator machine: ${w}`);const ee=o.getMachines();if(ee.length===1&&ee[0].sourceKey===V)return!1;if(await o.removeAllMachines(),!await o.addCatalogMachine(V,{resetView:!0}))throw new Error(`Could not load simulator machine: ${V}`);return!0}async function b(w){try{const V=i.getResource("flightRecorder");if(!V)throw new Error("This simulator has no browser flight recorder");V.extendedReference=!0,await V.ensureConnected(w),u=null}catch(V){u=V.message,c.warn("hp-sim-3d: recording startup failed:",u)}}function P(w,V){var le;const ee=i.getResource("flightRecorder");ee!=null&&ee.error&&(c.warn("hp-sim-3d: clearing failed recording before simulator configuration:",ee.error),ee.disconnect());const se=y.admit(w);if(!se){h=`The motion session is no longer valid (${y.refusal(w)}); reset hp-sim first.`;return}const X=p(),te=(le=X==null?void 0:X.sentAngles)==null?void 0:le.call(X,i),fe=()=>w.recordingUrl?b(w.recordingUrl):void 0;return w.machineType?v(w.machineType).then(_e=>S(V,()=>{var Se,Ie;const Te=p();(Te!==X||_e&&((Se=Te==null?void 0:Te.hasMotionProducer)!=null&&Se.call(Te)||((Ie=Te==null?void 0:Te.getQueueLength)==null?void 0:Ie.call(Te))>0))&&y.invalidate(se,"world_or_ownership_changed",w),(x(w)||_e)&&y.rebind(se,te)}),_e=>{h=_e.message}).then(fe):(x(w)&&y.rebind(se,te),fe())}function N(w,V){var _e,Te;if(Number.isFinite(w.expiresInMs)&&performance.now()-V>w.expiresInMs){E({type:"reset_rejected",reason:"reset_expired",session:w.session});return}const ee=()=>E({type:"reset_ack",session:w.session,generation:i.getResource("sceneGeneration")||0}),se=y.resetPlan(w);if(se==="repeat"){ee();return}if(se!=="apply"){E({type:"reset_rejected",reason:se,session:w.session});return}if(!(t!=null&&t.handleUserReset)){y.reset(w,{applied:!1}),E({type:"reset_rejected",reason:"reset_unsupported",session:w.session});return}const X=p(),te=X==null?void 0:X.originEpoch,fe=!((_e=t.isFinishAsapActive)!=null&&_e.call(t))&&t.handleUserReset()!==!1,le=p()!==X||((Te=p())==null?void 0:Te.originEpoch)!==te;y.reset(w,{applied:fe,originPending:le}),fe?ee():E({type:"reset_rejected",reason:"finish_asap_active",session:w.session})}function k(w,V,ee){var X,te,fe,le,_e,Te,Se;switch((w.type!=="encoder_request"||(X=w.axes)!=null&&X.length)&&m("external_payload_received",w),w.type){case"encoder_request":w.requestId!=null&&Array.isArray(w.axes)&&I(w);return;case"simulation_settings":return P(w,V);case"reset":return N(w,ee);case"pause":(te=n==null?void 0:n.pause)==null||te.call(n);return;case"resume":(fe=n==null?void 0:n.resume)==null||fe.call(n);return;case"set_speed_scale":Number.isFinite(w.value)&&w.value>0&&((le=t==null?void 0:t.applyTimeScaleChange)==null||le.call(t,w.value,{show:!0}));return;case"position_trace_mode":{const Ie=i.getResource("renderSystem");(_e=Ie==null?void 0:Ie.setPositionTraceEnabled)==null||_e.call(Ie,!!w.enabled),(Te=Ie==null?void 0:Ie.update)==null||Te.call(Ie,i,0),(Se=s==null?void 0:s.updatePositionTraceToggleUI)==null||Se.call(s);return}}const se=[];if(w.type==="command"&&w.command&&se.push(w.command),Array.isArray(w.commands))for(const Ie of w.commands)Ie&&se.push(Ie);T(se,w),typeof w.reply=="string"&&w.reply.trim().length>0&&c.info("hp-sim-3d: gcode reply",w.reply.trim())}function K(w){if(!w||w.receiver!=null&&w.receiver!==l)return Promise.resolve([]);const V=performance.now();return A(ee=>k(w,ee,V))}function Q(w){K(w&&w.session==null?{...w,session:""}:w)}function J(){e&&(d||(d=iM({url:e,WebSocketCtor:a,logger:c,onPayload:Q,onOpen(){_=!0,E({type:"hello"})},onClose(){y.connectionLost()}})),d.connect())}return{connect:J,handlePayload:K}}const Nn=i=>[i.x,i.y,i.z],Ku=i=>i?[i.x,i.y,i.z,i.w]:[0,0,0,1],lo=i=>String(i).replace(/[^a-zA-Z0-9_.-]/g,"_"),Md=(i,e)=>{var t;return((t=i.getComponent(e,yn))==null?void 0:t.id)||"default"},to=(i,e)=>{var t;return`${lo(((t=i.getComponent(e,$t))==null?void 0:t.name)||"entity")}_${e}`},rM=(i,e)=>`world/machines/${lo(Md(i,e))}`;function bd(i,e){const t=i.getComponent(e,Ki);if(t)return`${bd(i,t.bodyEntity)}/members/${to(i,e)}`;const n=i.getComponent(e,$t),s=n!=null&&n.tags.includes("Anchor")?"anchors":"bodies";return`${rM(i,e)}/${s}/${to(i,e)}`}function oM(i){var t;const e=i.query([st]).map(n=>{const s=i.getComponent(n,Ki),r=i.getComponent(n,$t);return{path:bd(i,n),name:(r==null?void 0:r.name)||`entity ${n}`,position:Nn((s==null?void 0:s.localPosition)||Zn(i,n)),quaternion:Ku((s==null?void 0:s.localOrientation)||ya(i,n)),kind:r!=null&&r.tags.includes("Anchor")?"anchor":"body"}});for(const n of i.query([vt])){const s=i.getComponent(n,vt);for(const[r,o]of Object.entries(s.centerSources)){const a=o.map(h=>Zn(i,h)).filter(Boolean);if(a.length===0)continue;const c=a.reduce((h,f)=>h.add(f),new $e).scale(1/a.length),l=(t=i.getComponent(o[0],Ki))==null?void 0:t.bodyEntity,u=l!=null&&o.every(h=>{var f;return((f=i.getComponent(h,Ki))==null?void 0:f.bodyEntity)===l})?ya(i,l):dh(s.centerSourceOffsets[r],c,o,i);e.push({path:`world/machines/${lo(r)}/effector`,name:"Effector",position:Nn(c),quaternion:Ku(u),kind:"effector"})}}return e}function aM(i,e,t,n,s){if(!["rolling","hybrid"].includes(e.linkTypes[t]))return null;const r=n.entityB,o=Zn(i,r),a=i.getComponent(r,In),c=ya(i,r),l=a!=null&&a.cablePlaneNormalLocal&&c?c.transformVector(a.cablePlaneNormalLocal).normalize():((a==null?void 0:a.cablePlaneNormal)||new $e(0,0,1)).clone().normalize(),d=n.attachmentPointB_world.clone().subtract(o),u=s.attachmentPointA_world.clone().subtract(o),h=d.length();if(h<1e-9)return null;const f=d.clone().normalize(),g=l.cross(f).normalize();let _=Math.atan2(u.dot(g),u.dot(f));e.cw[t]&&_>0&&(_-=Math.PI*2),!e.cw[t]&&_<0&&(_+=Math.PI*2);const m=Array.from({length:17},(p,E)=>{const S=_*E/16;return Nn(o.clone().add(f,h*Math.cos(S)).add(g,h*Math.sin(S)))});return m[0]=Nn(n.attachmentPointB_world),m[16]=Nn(s.attachmentPointA_world),m}function cM(i,e){if(!e.jointEntities.length)return 0;const t=i.getComponent(e.jointEntities[0],Vt),n=i.getComponent(e.jointEntities.at(-1),Vt);let s=0;for(const[r,o]of[[0,t.entityA],[e.linkTypes.length-1,n.entityB]]){const a=i.getComponent(o,xt);if(!a)continue;const c=i.getComponent(o,Mc);if(a.torqueMode||!Number.isFinite(c==null?void 0:c.angle))return null;const l=c.angle-(a.missedStepEncoderOffset||0),d=a.commandedAngle-a.deltaAngle,u=ef(i,e,r,o,d-l);s-=u-(e.stored[r]||0)}return s}function lM(i,e){const t=i.getResource("gravity"),n=(t==null?void 0:t.lengthSq())>1e-9?t.clone().normalize().scale(-1):new $e(0,0,1);return i.query([vn]).map(s=>{var g;const r=i.getComponent(s,vn),o=r.jointEntities.map(_=>i.getComponent(_,Vt)),a=o.map((_,m)=>{const p=_.attachmentPointA_world.distanceTo(_.attachmentPointB_world),E=e==="full"&&_.restLength>p+1e-9?16:1,S=new Float64Array((E+1)*3);e==="full"?ud(S,_.attachmentPointA_world,_.attachmentPointB_world,_.restLength,n,E):(S.set(Nn(_.attachmentPointA_world),0),S.set(Nn(_.attachmentPointB_world),3));const y=Math.max(0,_.constraintForceMagnitude||0,_.transferredConstraintForceMagnitude||0),A=_.attachmentPointB_world.clone().subtract(_.attachmentPointA_world).normalize();return{name:to(i,r.jointEntities[m]),points:Array.from({length:E+1},(T,C)=>Array.from(S.subarray(C*3,C*3+3))),rest_length:_.restLength,geometric_length:p,force_n:y,force_vector_n:Nn(A.scale(y)),origin:Nn(_.attachmentPointA_world)}}),c=r.stored.slice(1,-1).reduce((_,m)=>_+m,0),l=a.reduce((_,m)=>_+m.rest_length,c),d=a.reduce((_,m)=>_+m.geometric_length,c),u=cM(i,r),h=u==null?null:l+u,f=[];for(let _=1;e==="full"&&_<o.length;_+=1){const m=aM(i,r,_,o[_-1],o[_]);m&&f.push(m)}return{machine:lo(Md(i,s)),name:to(i,s),color:((g=i.getComponent(r.jointEntities[0],Ot))==null?void 0:g.color)||"#ffff00",segments:a,wraps:f,lengths:{commanded:h,actual:l,geometric:d,error:h==null?null:l-h,stretch:d-l}}})}function Ed(i,{geometryDetail:e="full"}={}){return{frames:oM(i),cables:lM(i,e)}}const uM=32,hM=256,Ju=1024*1024,dM=65536,fM=32*1024*1024,pM="Click to start recording to the local Rerun flight recorder";class mM{constructor({world:e,button:t,url:n="ws://127.0.0.1:9877",WebSocketClass:s=globalThis.WebSocket,source:r="browser",recordPhysics:o=!0,nonFatal:a=!1}){this.world=e,this.button=t,this.url=n,this.WebSocketClass=s,this.source=r,this.recordPhysics=o,this.nonFatal=a,this.socket=null,this.pending=0,this.pendingEvents=0,this.pendingEventBytes=0,this.eventBatch=[],this.eventBatchBytes=0,this.eventBatches=[],this.eventTimer=null,this.eventEncoder=new TextEncoder,this.ackSequence=0,this.error=null,this.generation=null,this.step=0,this.time=0,this.sampleStride=1,this.geometryDetail="full",this.lastSentStep=null,this.acknowledged=!1,t==null||t.addEventListener("click",()=>this.socket?this.disconnect():this.connect())}setStatus(e,t,n=!!this.socket){this.button&&(this.button.textContent=e,this.button.title=t,this.button.setAttribute("aria-pressed",String(n)))}connect(){if(this.socket)return;const e=new this.WebSocketClass(this.url);this.socket=e,this.generation=null,this.session=globalThis.crypto.randomUUID(),this.pending=0,this.pendingEvents=0,this.pendingEventBytes=0,this.eventBatch=[],this.eventBatchBytes=0,this.eventBatches=[],this.error=null,this.stopping=!1,this.acknowledged=!1,this.setStatus("Connecting…",`Connecting to the Rerun flight recorder at ${this.url}`),e.addEventListener("open",()=>{this.socket===e&&(this.setStatus("● Recording","Recording to Rerun. Click to stop."),this.recordPhysics||e.send(JSON.stringify({version:1,type:"event_source",source:this.source,session:this.session})),this.update(this.world,0))}),e.addEventListener("message",t=>{if(this.socket!==e)return;const n=JSON.parse(t.data);if(n.type==="recording_stop"){this.stopping=!0,this.drain().then(()=>this.disconnect()).catch(s=>this.fail(s));return}if(n.type==="recording_config"&&(this.sampleStride=n.sample_stride,this.geometryDetail=n.geometry_detail),n.type==="ack"&&(this.ackSequence+=1,this.acknowledged=!0,this.pending=Math.max(0,this.pending-1)),n.type==="event_ack"){const s=this.eventBatches[0];if(!s||n.count!==s.count){this.fail(new Error("Invalid flight recorder event acknowledgement"));return}this.eventBatches.shift(),this.ackSequence+=1,this.pendingEvents-=s.count,this.pendingEventBytes-=s.bytes}}),e.addEventListener("close",t=>{if(this.socket!==e)return;const n=!!this.error;this.error||(this.error=t.reason?`Flight recorder disconnected: ${t.reason}`:"Flight recorder disconnected"),clearTimeout(this.eventTimer),this.eventTimer=null,this.socket=null,this.pending=0,n?this.setStatus("Failed",`Could not reach the Rerun flight recorder at ${this.url}. Is the receiver running?`,!1):this.setStatus("Disconnected",`Rerun flight recorder disconnected. Click to reconnect to ${this.url}`,!1)}),e.addEventListener("error",()=>{this.socket===e&&(this.error="Flight recorder connection error",this.setStatus("Failed",`Could not reach the Rerun flight recorder at ${this.url}. Is the receiver running?`))})}disconnect(){var e;this.error||this.flushEvents(),clearTimeout(this.eventTimer),this.eventTimer=null,(e=this.socket)==null||e.close(),this.socket=null,this.pending=0,this.error=null,this.setStatus("Off",pM,!1)}fail(e){var t;this.error||(this.error=(e==null?void 0:e.message)??String(e)),clearTimeout(this.eventTimer),this.eventTimer=null,(t=this.socket)==null||t.close(),this.socket=null,this.setStatus("Failed",`Rerun recording failed: ${this.error}`,!1)}async ensureConnected(e,t=5e3){if(this.socket&&this.url!==e)throw new Error(`Already recording to ${this.url}`);this.url=e,this.connect();const n=this.socket;if(!(n.readyState===1&&this.acknowledged))try{await new Promise((s,r)=>{const o=setTimeout(()=>l(new Error("Rerun connection timed out")),t),a=d=>{JSON.parse(d.data).type==="ack"&&l()},c=()=>l(new Error("Rerun connection failed"));function l(d){clearTimeout(o),n.removeEventListener("message",a),n.removeEventListener("error",c),n.removeEventListener("close",c),d?r(d):s()}n.addEventListener("message",a),n.addEventListener("error",c),n.addEventListener("close",c)})}catch(s){throw this.socket===n&&this.disconnect(),s}}readyForStep(){return this.error?this.nonFatal:!this.socket||this.socket.readyState===1&&this.pending<uM}async drain(e=1e4,{all:t=!0,wallTimeoutMs:n=12e4}={}){this.flushEvents();const s=this.socket;let r=this.ackSequence,o=performance.now()+e;const a=performance.now()+n;for(;;){if(this.error||!s||this.socket!==s||s.readyState!==1)throw new Error(this.error||"Flight recorder disconnected");if(t?!this.pending&&!this.pendingEvents:this.readyForStep())return;if(r!==this.ackSequence&&(r=this.ackSequence,o=performance.now()+e),performance.now()>o||performance.now()>a)throw new Error("Flight recorder did not acknowledge samples");await new Promise(c=>setTimeout(c,5))}}recordEvent(e,t){var n,s;if(!this.stopping){if(this.error){if(this.nonFatal)return;throw new Error(this.error)}if(!(!this.socket||this.socket.readyState!==1||!this.extendedReference))try{const r=this.world.getResource("researchClock"),o=JSON.stringify({version:1,type:"autocal_event",source:this.source,wall_time_ms:Date.now(),wall_time_source:`${this.source}.Date.now`,monotonic_ms:performance.now(),kind:e,payload:t,sim_time_s:(r==null?void 0:r.time)??null,sim_time_source:r?`${this.source}.researchClock`:"unavailable",session:this.session,generation:this.world.getResource("sceneGeneration")||0,recorder_sim_time_s:this.time}),a=this.eventEncoder.encode(o).byteLength;if(this.pendingEvents>=dM||this.pendingEventBytes+a>fM){const c=new Error("Flight recorder event queue exceeded its limit; capture is incomplete");if(this.fail(c),!this.nonFatal)throw c;return}this.eventBatchBytes+a>Ju&&this.flushEvents(),this.eventBatch.push(o),this.eventBatchBytes+=a,this.pendingEvents+=1,this.pendingEventBytes+=a,this.eventBatch.length>=hM||this.eventBatchBytes>=Ju?this.flushEvents():this.eventTimer||(this.eventTimer=setTimeout(()=>{try{this.flushEvents()}catch(c){if(!this.nonFatal)throw c}},20),(s=(n=this.eventTimer).unref)==null||s.call(n))}catch(r){if(this.fail(r),!this.nonFatal)throw r}}}flushEvents(){var e;if(clearTimeout(this.eventTimer),this.eventTimer=null,!(!this.eventBatch.length||((e=this.socket)==null?void 0:e.readyState)!==1))try{this.socket.send(`{"version":1,"type":"autocal_event_batch","events":[${this.eventBatch.join(",")}]}`),this.eventBatches.push({count:this.eventBatch.length,bytes:this.eventBatchBytes}),this.eventBatch=[],this.eventBatchBytes=0}catch(t){throw this.fail(t),t}}update(e,t){var s;if(this.stopping||this.error||!this.socket||this.socket.readyState!==1)return;const n=e.getResource("sceneGeneration")||0;if(n!==this.generation&&(this.generation=n,this.step=0,this.time=0,this.lastSentStep=null,this.recordEvent("scene_context",((s=this.contextProvider)==null?void 0:s.call(this))||{})),t>0&&(this.step+=1,this.time+=t),!(!this.recordPhysics||this.lastSentStep!==null&&this.step-this.lastSentStep<this.sampleStride)){this.lastSentStep=this.step;try{this.flushEvents(),this.socket.send(JSON.stringify({source:this.source,sample_stride:this.sampleStride,geometry_detail:this.geometryDetail,research_clock:e.getResource("researchClock")||null,wall_time_ms:Date.now(),speed_scale:e.getResource("timeScale")||1,version:1,session:this.session,generation:n,step:this.step,time:this.time,dt:t,...Ed(e,{geometryDetail:this.geometryDetail})})),this.pending+=1}catch(r){if(this.fail(r),!this.nonFatal)throw r}}}}function gM({world:i,runtime:e,machines:t,commands:n,recorder:s,inspection:r,scenes:o=[],pageId:a=crypto.randomUUID()}){const c=[];function l(f=null){var _,m;const g=i.getResource("researchClock")||{step:0,time:0};return{backend:"browser-js",page_id:a,scene_generation:i.getResource("sceneGeneration"),sim_step:g.step,sim_time_s:g.time,timeline:"sim_step",selected_entity:f,scenes:t.getActiveSourceKeys(),paused:!!((_=i.getResource("pauseState"))!=null&&_.paused),recording:((m=s.socket)==null?void 0:m.readyState)===1&&s.generation===i.getResource("sceneGeneration")?{session:s.session,generation:s.generation,step:s.step,time:s.time}:null}}function d(){var f;return{...l(),...Ed(i),inspection:r.getState(),queue_length:((f=n.getRemoteSystem())==null?void 0:f.getQueueLength())||0}}function u(f,g){c.push({action:f,args:structuredClone(g),context:l(),submitted_at:new Date().toISOString()})}async function h(f,g={}){var m;if(f==="capabilities")return{backend:"browser-js",page_id:a,actions:["observe","pause","resume","step","reset","load_scene","commands","record","capture_context","interventions"],scenes:o,limits:{steps:1e4,commands:1e4},command_units:"motor radians; geometry metres; torque Nm"};if(f==="observe")return d();if(f==="interventions")return structuredClone(c);if(f==="capture_context"){if(typeof g.message!="string"||!g.message.trim())throw new Error("Supply a research message");const p={...l(g.selected_entity??null),message:g.message,capture_id:crypto.randomUUID(),submitted_at:new Date().toISOString(),observation:d()};return c.push({action:f,context:structuredClone(p)}),p}const _=e.getGameControls();if(!_)throw new Error("Simulation is not ready");if(f==="pause")_.pause();else if(f==="resume")_.resume();else if(f==="step")await _.advanceFixedSteps(g.steps??1);else if(f==="reset"){const p=i.getResource("sceneGeneration");if(n.handleUserReset(),i.getResource("sceneGeneration")===p)throw new Error("Reset was blocked by the current application state")}else if(f==="load_scene"){if(!o.includes(g.scene))throw new Error("Select a scene from capabilities");const p=await t.addCatalogMachine(g.scene,{resetView:!0});if(!p)throw new Error("Scene could not be loaded");for(const E of[...t.getMachines()])E.id!==p.id&&await t.removeMachine(E.id);n.handleUserReset()}else if(f==="commands"){const p=n.getRemoteSystem();if(!p)throw new Error("Scene has no remote motor controller");if(!((m=i.getResource("pauseState"))!=null&&m.paused)||p.hasMotionProducer())throw new Error("Pause and finish the active worker before submitting commands");p._ensureAxisMapping(i);const E=g.commands;if(!Array.isArray(E)||E.length+p.getQueueLength()>1e4)throw new Error("Supply up to 10000 commands");const S=new Set(Object.keys(p.axisToEntity));for(const y of E){if(!y||typeof y!="object"||Array.isArray(y))throw new Error("Command must be an object");if(Object.keys(y).length){if(!["Move","Add to reference","SetTorqueMode","SetPositionMode"].includes(y.type))throw new Error("Unknown command type");if(y.type.startsWith("Set")){if(!S.has(y.axis)||y.type==="SetTorqueMode"&&!Number.isFinite(y.torqueNm))throw new Error("Invalid motor mode")}else for(const[A,T]of Object.entries(y.axes||Object.fromEntries(Object.entries(y).filter(([C])=>C!=="type"))))if(!S.has(A)&&A!=="E"||!Number.isFinite(T))throw new Error("Unknown axis or non-finite target")}}for(const y of E)p.addCommand(structuredClone(y))}else if(f==="record")g.enabled===!1?s.disconnect():s.connect();else throw new Error("Unknown browser action");return u(f,g),d()}return{execute:h,context:l,recordHumanIntervention:f=>u("human_control",{control:f})}}async function _M({api:i,document:e,window:t,url:n}){var g;const s=["capabilities","observe","pause","resume","step","reset","load_scene","commands","record","capture_context","interventions"];if(typeof((g=e.modelContext)==null?void 0:g.registerTool)=="function")for(const _ of s)await e.modelContext.registerTool({name:`hp_sim5_${_}`,description:`Operate this exact browser-js page: ${_}. Native Python is a separate world.`,inputSchema:{type:"object",properties:{steps:{type:"integer",minimum:1,maximum:1e4},scene:{type:"string"},commands:{type:"array",items:{type:"object"},maxItems:1e4},enabled:{type:"boolean"},message:{type:"string"},selected_entity:{type:"string"}},additionalProperties:!1},annotations:{readOnlyHint:["capabilities","observe","interventions"].includes(_)},execute:m=>i.execute(_,m)});const r=e.getElementById("controls");if(r==null||r.addEventListener("click",_=>{var p,E;const m=(E=(p=_.target).closest)==null?void 0:E.call(p,"button, input");m!=null&&m.id&&i.recordHumanIntervention(m.id)},{capture:!0}),r==null||r.addEventListener("change",_=>{_.target.id&&i.recordHumanIntervention(_.target.id)},{capture:!0}),!n)return;const o=new t.WebSocket(n);let a=Promise.resolve();o.addEventListener("message",_=>{a=a.then(async()=>{const m=JSON.parse(_.data);try{const p=await i.execute(m.action,m.args);o.send(JSON.stringify({id:m.id,result:p}))}catch(p){o.send(JSON.stringify({id:m.id,error:p.message}))}})}),o.addEventListener("open",()=>o.send(JSON.stringify({type:"ready",...i.context()}))),t.addEventListener("pagehide",()=>o.close(),{once:!0});const c=e.getElementById("controls"),l=e.createElement("div"),d=e.createElement("span");d.textContent=`Research backend: browser-js (${i.context().page_id.slice(0,8)}) `;const u=e.createElement("input");u.placeholder="Research note about this state",u.setAttribute("aria-label","Research note");const h=e.createElement("input");h.placeholder="Entity or measurement (optional)",h.setAttribute("aria-label","Research entity");const f=e.createElement("button");f.textContent="Capture for research",f.addEventListener("click",async()=>{try{if(o.readyState!==1)throw new Error("Research supervisor is disconnected");const _=await i.execute("capture_context",{message:u.value,selected_entity:h.value||null});o.send(JSON.stringify({type:"context",result:_})),d.textContent=`Captured browser-js step ${_.sim_step} (${_.sim_time_s.toFixed(3)} s) `}catch(_){d.textContent=_.message}}),l.append(d,u,h,f),c==null||c.append(l)}function yM(i,e,t){const n=e||i.getElementById("myCanvas"),s=t||i.getElementById("controls"),r=(n==null?void 0:n.closest(".sim-app"))||null,o=(s==null?void 0:s.querySelector(".sim-buttons"))||null,a=(o==null?void 0:o.querySelector(".sim-machines"))||null,c=(o==null?void 0:o.querySelector(".sim-settings"))||null,l=i.getElementById("qualityToggleWrapper");return{canvas:n,controlsRoot:s,simApp:r,simButtons:o,printLogoBtn:i.getElementById("printLogoBtn"),encoderReplayBtn:i.getElementById("encoderReplayBtn"),referenceReplayBtn:i.getElementById("referenceReplayBtn"),printSquareBtn:i.getElementById("printSquareBtn"),uploadBtn:i.getElementById("uploadBtn"),gcodeInput:i.getElementById("gcodeFile"),uploadGuide:i.getElementById("uploadGuide"),resetBtn:i.getElementById("resetBtn"),pauseBtn:i.getElementById("pauseBtn"),finishAsapBtn:i.getElementById("finishAsapBtn"),positionTraceBtn:i.getElementById("positionTraceBtn"),positionTraceClearBtn:i.getElementById("positionTraceClearBtn"),measureBtn:i.getElementById("measureBtn"),rerunBtn:i.getElementById("rerunBtn"),measureClearBtn:i.getElementById("measureClearBtn"),zoomInBtn:i.getElementById("zoomInBtn"),zoomOutBtn:i.getElementById("zoomOutBtn"),panModeBtn:i.getElementById("panModeBtn"),speedSlowerBtn:i.getElementById("speedSlowerBtn"),speedFasterBtn:i.getElementById("speedFasterBtn"),secondaryControls:i.getElementById("simSecondaryControls"),fullscreenBtn:i.getElementById("fullscreenBtn"),referenceToggle:i.getElementById("referenceToggle"),speedStatusEl:i.getElementById("speedStatus"),machinesContainer:a,machinesToggle:i.getElementById("machinesToggle"),machinesCurrent:i.getElementById("machinesCurrent"),machinesMenu:i.getElementById("machinesMenu"),settingsContainer:c,settingsToggle:i.getElementById("settingsToggle"),settingsMenu:i.getElementById("settingsMenu"),presetMachinesList:i.getElementById("presetMachinesList"),customMachinesSection:i.getElementById("customMachinesSection"),customMachinesList:i.getElementById("customMachinesList"),machinesRemoveAllBtn:i.getElementById("machinesRemoveAllBtn"),printStatusEl:i.getElementById("printStatus"),asapStatusEl:i.getElementById("asapStatus"),asapProgress:i.getElementById("asapProgress"),asapDetail:i.getElementById("asapDetail"),cancelAsapBtn:i.getElementById("cancelAsapBtn"),qualityHudEl:i.getElementById("qualityHud"),qualityHistoryHud:i.getElementById("qualityHistoryHud"),qualityHistoryToggleBtn:i.getElementById("qualityHistoryToggle"),qualityHistoryList:i.getElementById("qualityHistoryList"),secondaryToggleBtn:i.getElementById("secondaryToggleBtn"),welcomeHint:i.getElementById("welcomeHint"),welcomeHintDismissBtn:i.getElementById("welcomeHintDismiss"),qualityToggle:i.getElementById("qualityToggle"),showForcesToggle:i.getElementById("showForcesToggle"),highlightSlackToggle:i.getElementById("highlightSlackToggle"),colorThemeSelect:i.getElementById("colorTheme"),lineLayeringToggle:i.getElementById("lineLayeringToggle"),closedLoopMotorsToggle:i.getElementById("closedLoopMotorsToggle"),motorStrength:i.getElementById("motorStrength"),motorStrengthValue:i.getElementById("motorStrengthValue"),physicsSubsteps:i.getElementById("physicsSubsteps"),qualityToggleLabel:(l==null?void 0:l.querySelector("span"))||null}}function ga(i,e){return["1","true","yes"].includes(((i==null?void 0:i.get(e))||"").toLowerCase())}function Qu(){return{async loadDefaultScene(){},bindUi(){},start(){}}}function vM({document:i=globalThis.document,window:e=globalThis.window,canvas:t=null,controlsRoot:n=null}={}){var C,I,x,v;if(!i)return Qu();const s=yM(i,t,n);if(!s.canvas||!s.controlsRoot)return Qu();const r=e!=null&&e.location?new URLSearchParams(e.location.search):null,o=uf({qualityEnabled:!!((C=s.qualityToggle)!=null&&C.checked),showConstraintForces:!!((I=s.showForcesToggle)!=null&&I.checked),lineLayeringEnabled:s.lineLayeringToggle?!!s.lineLayeringToggle.checked:!0,closedLoopMotorsEnabled:!!((x=s.closedLoopMotorsToggle)!=null&&x.checked)}),a=new tf,c=new mM({world:a,button:s.rerunBtn,url:(r==null?void 0:r.get("rerun_ws"))||"ws://127.0.0.1:9877",WebSocketClass:e==null?void 0:e.WebSocket,nonFatal:!0});c.extendedReference=ga(r,"extended_autocal"),a.setResource("flightRecorder",c),(v=e==null?void 0:e.addEventListener)==null||v.call(e,"pagehide",()=>c.disconnect()),a.setResource("performanceMonitor",new lf({enabled:ga(r,"perf"),logEverySteps:3e3,slowStepMs:8}));const l=af(),d=kf(),u=zf({world:a,state:o}),h={machineMenu:null,settingsMenu:null,machines:null,commands:null,external:null};let f=null,g=null;const _=ip({document:i,world:a,state:o,hudElement:s.qualityHudEl,historyHud:s.qualityHistoryHud,historyToggle:s.qualityHistoryToggleBtn,historyList:s.qualityHistoryList,qualityToggle:s.qualityToggle,getMachines:()=>h.machines.getMachines(),getMachineDisplayName:b=>h.machines.getMachineDisplayName(b),getReferenceOverlayState:()=>{var b;return((b=f==null?void 0:f.getState)==null?void 0:b.call(f))||o.referenceOverlay},onDetailsExpandedChange:b=>g==null?void 0:g.setQualityDetailsExpanded(b)});f=fp({world:a,state:o,dom:s,quality:_});const m=Yf({world:a,state:o,toggles:s,onColorThemeChanged:()=>h.machines.updatePrintColors(),onLineLayeringChanged:()=>{var b,P;return(P=(b=h.commands)==null?void 0:b.handleUserReset)==null?void 0:P.call(b)},canChangeLineLayering:()=>{var b;return!((b=h.commands)!=null&&b.isFinishAsapActive())}});g=xp({document:i,window:e,world:a,state:o,dom:s,runtime:u,machines:{getMachines:()=>h.machines.getMachines()},machineMenu:{syncPlacement:()=>{var b,P,N,k;(P=(b=h.machineMenu)==null?void 0:b.syncPlacement)==null||P.call(b),(k=(N=h.settingsMenu)==null?void 0:N.syncPlacement)==null||k.call(N)}},inspectionTools:f});const p=Rf({state:o,getDtSec:()=>a.getResource("dt")??o.simDtSec,getRemoteSystem:()=>{var b,P;return((P=(b=h.commands)==null?void 0:b.getRemoteSystem)==null?void 0:P.call(b))||null},onWorkerDrained:()=>{var b,P;return(P=(b=h.commands)==null?void 0:b.finishJob)==null?void 0:P.call(b)},onWorkerError:()=>{var b,P;return(P=(b=h.commands)==null?void 0:b.handleWorkerError)==null?void 0:P.call(b)}});h.machineMenu=_l({document:i,window:e,dom:s,isMobileLayout:()=>g.isMobileLayout()}),h.settingsMenu=_l({document:i,window:e,dom:{machinesContainer:s.settingsContainer,machinesToggle:s.settingsToggle,machinesMenu:s.settingsMenu},isMobileLayout:()=>g.isMobileLayout()}),h.machines=PS({document:i,world:a,state:o,dom:s,catalog:l,defaultSourceKey:of,sceneQueue:d,featureFlags:m,quality:_,runtime:u,view:g,getCommands:()=>h.commands}),h.commands=ZS({window:e,world:a,state:o,dom:s,machines:h.machines,inspectionTools:f,workers:p,quality:_,runtime:u,view:g,uploadPresetConfig:ff(s.gcodeInput)}),h.external=sM({world:a,machines:h.machines,featureFlags:m,url:nM((r==null?void 0:r.get("gcode_ws"))||(r==null?void 0:r.get("rrf_ws"))||null),commands:h.commands,runtime:u,inspectionTools:f});const E=gM({world:a,runtime:u,machines:h.machines,commands:h.commands,recorder:c,inspection:f,scenes:[...l.keys()]});c.contextProvider=()=>{var b;return{url:(b=e==null?void 0:e.location)==null?void 0:b.href,machines:h.machines.getMachines().map(({id:P,sourceKey:N,sourceUrl:k,sourceText:K})=>({id:P,sourceKey:N,sourceUrl:k,sourceText:K})),settings:Object.fromEntries(["gravity","dt","timeScale","enableLayering","layeringFrictionEffectiveRadius","closedLoopMotorsEnabled","motorStrength","physicsSubsteps","pauseState"].map(P=>[P,a.getResource(P)])),inspection:f.getState()}};let S=null,y=!1,A=!1;function T(){return S||(S=(async()=>(a.getResource("cableSolverBackend")||a.setResource("cableSolverBackend",await cf((e==null?void 0:e.fetch)??globalThis.fetch,e??globalThis)),h.machines.loadDefaultMachine()))()),S}return{research:E,loadDefaultScene:T,bindUi(){y||(y=!0,_.bindUi(),m.bindUi(),f.bindUi(),g.bindUi(),h.machineMenu.bindUi(),h.settingsMenu.bindUi(),h.machines.bindUi(),h.commands.bindUi())},async start(){if(A)return;A=!0,await T(),u.start(()=>h.machines.rebuildScene(),{onTimeScaleChange:P=>h.commands.handleRuntimeTimeScaleChange(P)}),u.reset({autoPause:!0});const b=e==null?void 0:e.frameElement;if(b!=null&&b.hasAttribute("data-pause-when-inert")){const P=()=>h.commands.setSuspended(b.inert||i.hidden);new MutationObserver(P).observe(b,{attributeFilter:["inert"]}),i.addEventListener("visibilitychange",P),P()}g.resetViewStateDefaults(),g.setNavigationCursorActive(!1),g.resetCanvasTapTracking(),g.reapplyViewState({clearExtrusions:!0}),g.setPanMode(!1),g.syncCanvasDimensions(),g.setSceneControlsEnabled(h.machines.getMachines().length>0),h.external.connect(),await _M({api:E,document:i,window:e,url:r==null?void 0:r.get("research_ws")}),(ga(r,"rerun")||r!=null&&r.has("rerun_ws"))&&c.connect()}}}async function eh(){const i=document.getElementById("myCanvas"),e=document.getElementById("controls"),t=vM({document,canvas:i,controlsRoot:e});await t.loadDefaultScene(),t.bindUi(),t.start()}document.readyState==="loading"?document.addEventListener("DOMContentLoaded",()=>{eh().catch(i=>{console.error("hp-sim-3d bootstrap failed:",i)})},{once:!0}):eh().catch(i=>{console.error("hp-sim-3d bootstrap failed:",i)});
