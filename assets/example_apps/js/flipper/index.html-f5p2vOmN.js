import"../../../modulepreload-polyfill-B5Qt9EMX.js";import{W as ve,O as Se,b as we,g as L,a as ke,V as ht,c as bt,m as Ut,d as Oe,P as D,e as Yt,R as K,M as At,G as Ae,f as Bt,A as It,h as Ft,i as Rt,j as Zt,k as Tt,C as gt,l as rt,n as Et,o as $,p as Y,q as Ot}from"../../../cable_scene_baker-Bcd9z0rv.js";const Be=`#usda 1.0
(
    doc = "A better USD scene for Flipper cable demo"
    metersPerUnit = 1
    startTimeCode = 0
    timeCodesPerSecond = 1500
    upAxis = "Y"
)
def Xform "World"
{
    def Xform "FlipperScene"
    {
        def Sphere "Ball1" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Ball"]
            rel material:binding = </World/PhysicsScene/BallMaterial>
            custom bool cable:linkable = 1
            double radius = 0.04
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.9, 0.95, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
            float physics:mass = 0.0028274333882308137
            float3 physics:angularVelocity = (0, 0, 0)
            matrix3d physics:inertiaTensor = ((1.272345024703866e-06, 0, 0), (0, 1.272345024703866e-06, 0), (0, 0, 1.272345024703866e-06))
        }

        def Sphere "Ball2" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Ball"]
            rel material:binding = </World/PhysicsScene/BallMaterial>
            custom bool cable:linkable = 1
            double radius = 0.03
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.08, 0.5, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
            float physics:mass = 0.0028274333882308137
            float3 physics:angularVelocity = (0, 0, 0)
            matrix3d physics:inertiaTensor = ((1.272345024703866e-06, 0, 0), (0, 1.272345024703866e-06, 0), (0, 0, 1.272345024703866e-06))
        }

        def Sphere "Obs1" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Obstacle"]
            bool physics:rigidBodyEnabled = 0
            custom float obstacle:pushVel = 2.7
            rel material:binding = </World/PhysicsScene/ObstacleMaterialBlue>
            double radius = 0.1
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.25, 0.6, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
        }

        def Sphere "Obs2" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Obstacle"]
            bool physics:rigidBodyEnabled = 0
            custom float obstacle:pushVel = 2.7
            rel material:binding = </World/PhysicsScene/ObstacleMaterialBlue>
            double radius = 0.1
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.75, 0.5, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
        }

        def Sphere "Obs3" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Obstacle"]
            rel material:binding = </World/PhysicsScene/ObstacleMaterialOrange>
            custom bool cable:linkable = 1
            custom float obstacle:pushVel = 2.7
            double radius = 0.12
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.7, 1, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
            float3 physics:angularVelocity = (0, 0, 5729.5779513082325)
            matrix3d physics:inertiaTensor = ((1.101288, 0, 0), (0, 1.101288, 0), (0, 0, 1.101288))
        }

        def Sphere "Obs4" (
            apiSchemas = ["PhysicsCollisionAPI", "PhysicsRigidBodyAPI", "PhysicsMassAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Obstacle"]
            rel material:binding = </World/PhysicsScene/ObstacleMaterialOrange>
            custom bool cable:linkable = 1
            custom float obstacle:pushVel = 2.7
            double radius = 0.1
            quatf xformOp:orient = (1, 0, 0, 0)
            double3 xformOp:translate = (0.2, 1.2, 0)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]
            float3 physics:angularVelocity = (0, 0, -5729.5779513082325)
            matrix3d physics:inertiaTensor = ((1.10070000000000000004, 0, 0), (0, 1.10070000000000000004, 0), (0, 0, 1.10070000000000000004))
        }

        def Xform "CablePath" (
            apiSchemas = ["CablePathAPI"]
        )
        {
            custom bool[] cablePath:clockwise = [1, 1, 1, 1]
            custom rel cablePath:joints = [
                </World/FlipperScene/Joint1>,
                </World/FlipperScene/Joint2>,
                </World/FlipperScene/Joint3>,
            ]
            custom token[] cablePath:linkTypes = ["hybrid-attachment", "rolling", "rolling", "hybrid-attachment"]
            custom double cablePath:halfWidth = 0.0025
            custom double[] cablePath:stored = [0, 0, 0, 0]
            custom token[] cablePath:storedMode = ["manual", "auto", "auto", "manual"]
            custom double cablePath:stiffnessPerUnitLength = 200
            custom double cablePath:dampingPerUnitLength = 0.0
            custom token cablePath:initPolicy = "deriveMissing"
        }

        def CableJoint "Joint1"
        {
            custom point3d localPos0 = (0.000855053528350, 0.029987812248706, 0.000000000000000)
            custom point3d localPos1 = (-0.099959374162354, 0.002850178427832, 0.000000000000000)
            custom rel physics:body0 = </World/FlipperScene/Ball2>
            custom rel physics:body1 = </World/FlipperScene/Obs4>
        }

        def CableJoint "Joint2"
        {
            custom point3d localPos0 = (0.033665169785031, 0.094162924462577, 0.000000000000000)
            custom point3d localPos1 = (0.040398203742037, 0.112995509355093, 0.000000000000000)
            custom rel physics:body0 = </World/FlipperScene/Obs4>
            custom rel physics:body1 = </World/FlipperScene/Obs3>
        }

        def CableJoint "Joint3"
        {
            custom point3d localPos0 = (0.091430194749516, 0.077720778998062, 0.000000000000000)
            custom point3d localPos1 = (-0.025906926332688, 0.030476731583172, 0.000000000000000)
            custom rel physics:body0 = </World/FlipperScene/Obs3>
            custom rel physics:body1 = </World/FlipperScene/Ball1>
        }

        def PhysicsRevoluteJoint "FixedObs3"
        {
            rel physics:body1 = </World/FlipperScene/Obs3>
            point3f physics:localPos0 = (0.7, 1, 0)
            point3f physics:localPos1 = (0, 0, 0)
            quatf physics:localRot0 = (1, 0, 0, 0)
            quatf physics:localRot1 = (1, 0, 0, 0)
            token physics:axis = "Z"
        }

        def PhysicsRevoluteJoint "FixedObs4"
        {
            rel physics:body1 = </World/FlipperScene/Obs4>
            point3f physics:localPos0 = (0.2, 1.2, 0)
            point3f physics:localPos1 = (0, 0, 0)
            quatf physics:localRot0 = (1, 0, 0, 0)
            quatf physics:localRot1 = (1, 0, 0, 0)
            token physics:axis = "Z"
        }

        def Xform "Flipper1" (
            apiSchemas = ["PhysicsRigidBodyAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Flipper"]
            rel material:binding = </World/PhysicsScene/FlipperMaterial>
            bool physics:kinematicEnabled = 1
            custom bool cable:linkable = 1
            custom float flipper:angularVelocity = 20
            custom float flipper:length = 0.2
            custom float flipper:maxRotation = 1
            custom float flipper:restAngle = -0.5
            double3 xformOp:translate = (0.26, 0.22, 0)
            quatf xformOp:orient = (0.9689124, 0, 0, -0.247404)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]

            def Capsule "Geom" (
                apiSchemas = ["PhysicsCollisionAPI"]
            )
            {
                double radius = 0.03
                double height = 0.2
                token axis = "X"
                double3 xformOp:translate = (0.1, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }

            def Xform "Tip"
            {
                custom bool cable:linkable = 1
                double3 xformOp:translate = (0.2, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }
        }

        def Xform "Flipper2" (
            apiSchemas = ["PhysicsRigidBodyAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Flipper"]
            rel material:binding = </World/PhysicsScene/FlipperMaterial>
            bool physics:kinematicEnabled = 1
            custom bool cable:linkable = 1
            custom float flipper:angularVelocity = 20
            custom float flipper:length = 0.2
            custom float flipper:maxRotation = -1
            custom float flipper:restAngle = 3.6415927
            double3 xformOp:translate = (0.74, 0.22, 0)
            quatf xformOp:orient = (-0.247404, 0, 0, 0.9689124)
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient"]

            def Capsule "Geom" (
                apiSchemas = ["PhysicsCollisionAPI"]
            )
            {
                double radius = 0.03
                double height = 0.2
                token axis = "X"
                double3 xformOp:translate = (0.1, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }

            def Xform "Tip"
            {
                custom bool cable:linkable = 1
                double3 xformOp:translate = (0.2, 0, 0)
                uniform token[] xformOpOrder = ["xformOp:translate"]
            }
        }

        def Mesh "Border" (
            apiSchemas = ["PhysicsCollisionAPI", "MaterialBindingAPI"]
        )
        {
            token[] ecs:tags = ["Border"]
            rel material:binding = </World/PhysicsScene/BorderMaterial>
            point3f[] points = [
                (0.74, 0.0, 0.0), (0.74, 0.25, 0.0), (0.98, 0.4, 0.0), (0.98, 1.68, 0.0),
                (0.02, 1.68, 0.0), (0.02, 0.4, 0.0), (0.26, 0.25, 0.0), (0.26, 0.0, 0.0),
                (0.74, 0.0, 0.1), (0.74, 0.25, 0.1), (0.98, 0.4, 0.1), (0.98, 1.68, 0.1),
                (0.02, 1.68, 0.1), (0.02, 0.4, 0.1), (0.26, 0.25, 0.1), (0.26, 0.0, 0.1)
            ]
            int[] faceVertexCounts = [4, 4, 4, 4, 4, 4, 4, 4]
            int[] faceVertexIndices = [
                0, 1, 9, 8, 1, 2, 10, 9, 2, 3, 11, 10, 3, 4, 12, 11,
                4, 5, 13, 12, 5, 6, 14, 13, 6, 7, 15, 14, 7, 0, 8, 15
            ]
            uniform token subdivisionScheme = "none"
        }
    }

    def PhysicsScene "PhysicsScene"
    {
        vector3f physics:gravityDirection = (0, -1, 0)
        float physics:gravityMagnitude = 4.00
        def Material "BallMaterial" (
            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
        )
        {
            def Shader "Shader"
            {
                color3f inputs:diffuseColor = (0.62745, 0.62745, 0.62745)
            }
            float physics:staticFriction = 0.2
            float physics:dynamicFriction = 0.2
            float physics:restitution = 0.6
        }

        def Material "ObstacleMaterialOrange" (
            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
        )
        {
            def Shader "Shader"
            {
                color3f inputs:diffuseColor = (1.0, 0.5, 0)
            }
            float physics:staticFriction = 0.2
            float physics:dynamicFriction = 0.2
        }

        def Material "ObstacleMaterialBlue" (
            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
        )
        {
            def Shader "Shader"
            {
                color3f inputs:diffuseColor = (0.059, 0.439, 0.565)
            }
            float physics:staticFriction = 0.2
            float physics:dynamicFriction = 0.2
        }

        def Material "FlipperMaterial" (
            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
        )
        {
            def Shader "Shader"
            {
                color3f inputs:diffuseColor = (1.0, 0, 0)
            }
            float physics:staticFriction = 0.01
            float physics:dynamicFriction = 0.01
            float physics:restitution = 0.6
        }

        def Material "BorderMaterial" (
            prepend apiSchemas = ["PhysicsMaterialAPI", "PhysxMaterialAPI"]
        )
        {
            def Shader "Shader"
            {
                color3f inputs:diffuseColor = (0, 0, 0)
            }
        }
    }
}
`,Mt=new ht(0,0,1),zt=1.7,Ie="/hp-sim5/",Fe=500,Qt=Math.PI/30,qt=2*Math.PI/5,Re=.1,Te=10,Ht=[{key:"enableLayering",label:"enableLayering",value:!0},{key:"layeringCollisionOverlayRadius",label:"collision/overlayRadius",value:!0},{key:"layeringCollisionOverlayRamp",label:"collision/overlayRamp",value:!0},{key:"layeringCollisionCircleSectors",label:"collision/circleSectors",value:!0},{key:"layeringCollisionSectorSolvers",label:"collision/sectorSolvers",value:!0},{key:"layeringCollisionPinchShare",label:"collision/pinchShare",value:!0},{key:"layeringVelocityContactOffset",label:"contact/velocityOffset",value:!0},{key:"layeringObstacleRawHitFilter",label:"obstacle/rawHitFilter",value:!0},{key:"layeringAttachmentUpdatePoints",label:"cable/updateAttachment",value:!0},{key:"layeringMergeJoints",label:"cable/mergeJoints",value:!0},{key:"layeringSplitJoints",label:"cable/splitJoints",value:!0},{key:"layeringHybridLinkStates",label:"cable/hybridLinkStates",value:!0},{key:"layeringClampJointRestLength",label:"cable/clampRestLength",value:!0},{key:"layeringRenderWraps",label:"render/layeredWraps",value:!0},{key:"layeringRenderCollisionOverlays",label:"render/collisionOverlays",value:!1},{key:"renderBumperHitFx",label:"render/bumperHitFx",value:!0},{key:"scoreBounceSoundEnabled",label:"audio/scoreBounce",value:!0}],z=Object.fromEntries(Ht.map(e=>[e.key,e.value])),H=document.getElementById("canvas"),c=H.getContext("2d"),ae=document.getElementById("stats"),Ee=document.getElementById("score"),$t=document.getElementById("pauseBtn");let re,le,k,P,j,st=!0,St=!1,wt=!1,ft=0,ut=0,at=[],Le=0,ce="N/A";const mt=e=>2*Math.atan2(e.z,e.w);function We(e,t){const n=t/2,o=Math.cos(n),s=Math.sin(n),a=e.z*o+e.w*s,i=e.w*o-e.z*s;e.z=a,e.w=i}const ot=(e,t)=>Number.isFinite(e)?e:t,G=(e,t)=>{const n=ot(e,t);return n>0?n:0},pt=(e,t)=>{const n=ot(e,t);return n<=0?0:n>=1?1:n};function vt(e){if(!Number.isFinite(e))return 0;for(;e<=-Math.PI;)e+=2*Math.PI;for(;e>Math.PI;)e-=2*Math.PI;return e}function Kt(e,t){let n=vt(t-e);return n<0&&(n+=2*Math.PI),n}function fe(e,t,n,o){const s=vt(e),a=vt(t),i=vt(n);return o?fe(-s,-a,-i,!1):Kt(a,s)<=Kt(a,i)+1e-9}function te(e,t,n){const o=n.x-t.x,s=n.y-t.y,a=(e.x-t.x)*o+(e.y-t.y)*s;if(a<=0)return{x:t.x,y:t.y};const i=o*o+s*s;return a>=i?{x:n.x,y:n.y}:{x:t.x+o*(a/i),y:t.y+s*(a/i)}}const Pt=(e,t,n)=>(n.x-t.x)*(e.y-t.y)-(n.y-t.y)*(e.x-t.x)<0,J=(e,t)=>e.x*t.y-e.y*t.x;function de(){const e=Se(we(le,{}).source),t=new ke,n=e.GetPrimAtPath("/World/PhysicsScene"),o=L(n,"physics:gravityDirection"),s=L(n,"physics:gravityMagnitude");t.setResource("gravity",new ht(o[0]*s,o[1]*s,o[2]*s)),j=1/e.ast.descriptor.assignments.find(r=>r.type==="assignment"&&r.identifier==="timeCodesPerSecond").value,t.setResource("dt",j);for(const r of Ht)t.setResource(r.key,z[r.key]);const a={score:0,border:null,bodies:[],bodyById:new Map,balls:[],obstacles:[],flippers:[],tips:[],grab:null,grabbedBall:null,activePairs:new Set,scoredBalls:new Set,frame:0,inputLog:[],contacts:{border:[],obstacle:[],flipper:[],ballBall:[]},fx:{bursts:[],wobble:new Map,pairs:new Set}},i=e.GetPrimAtPath("/World/FlipperScene"),d={},p=bt(i,"Border"),{color:m,friction:M,restitution:w}=Ut(e,p);a.border={points:L(p,"points").slice(0,8).map(r=>({x:r[0],y:r[1]})),color:m||"#000000",friction:M,restitution:w};function b(r,u,l){var S,x,v,A,O;const f=B=>t.getComponent(r,B),g=f(Ft),C={id:r,kind:u,color:l,pos:f(D).pos,prevPos:((S=f(Zt))==null?void 0:S.pos)??null,vel:((x=f(Yt))==null?void 0:x.vel)??null,quat:((v=f(Bt))==null?void 0:v.quaternion)??null,prevQuat:((A=f(Rt))==null?void 0:A.quaternion)??null,omega:((O=f(It))==null?void 0:O.omega)??null,radiusC:f(K)??null,massC:f(At)??null,invInertiaTensor:(g==null?void 0:g.invInertiaTensor)??null,restitutionC:f(Tt)??null,frictionC:f(gt)??null,linkC:f(rt)??null,overlay:null,sectors:[]};return a.bodies.push(C),a.bodyById.set(r,C),C}for(const r of Oe(i)){const u=L(r,"ecs:tags")||[],l=L(r,"xformOp:translate");if(!u.length||!l)continue;const{color:f,friction:g,restitution:C}=Ut(e,r),S=L(r,"cable:linkable");if(u.includes("Ball")){const x=t.createEntity();t.addComponent(x,new D(l[0],l[1],l[2])),t.addComponent(x,new Yt(0,0,0)),t.addComponent(x,new K(L(r,"radius"))),t.addComponent(x,new At(L(r,"physics:mass"))),t.addComponent(x,new Ae),t.addComponent(x,new Bt(0,0,0,1)),t.addComponent(x,new It(0,0,0)),t.addComponent(x,new Ft(L(r,"physics:inertiaTensor")[2][2])),t.addComponent(x,new Rt(0,0,0,1)),t.addComponent(x,new Zt(l[0],l[1],l[2])),C!==null&&t.addComponent(x,new Tt(C)),g!==null&&t.addComponent(x,new gt(g)),S&&t.addComponent(x,new rt(l[0],l[1],l[2],null,Mt)),d[r.name]=x,a.balls.push(b(x,"ball",f||"#a0a0a0"))}else if(u.includes("Obstacle")){const x=t.createEntity(),v=L(r,"physics:angularVelocity"),A=v?v[2]*Math.PI/180:0;t.addComponent(x,new D(l[0],l[1],l[2])),t.addComponent(x,new At(-1)),t.addComponent(x,new K(L(r,"radius"))),g!==null&&t.addComponent(x,new gt(g)),A!==0&&(t.addComponent(x,new Bt(0,0,0,1)),t.addComponent(x,new It(0,0,A)),t.addComponent(x,new Ft(L(r,"physics:inertiaTensor")[2][2])),t.addComponent(x,new Rt(0,0,0,1))),S&&t.addComponent(x,new rt(l[0],l[1],l[2],null,Mt)),d[r.name]=x;const O=b(x,"obstacle",f||"#ffffff");O.pushVel=L(r,"obstacle:pushVel")||0,a.obstacles.push(O)}else if(u.includes("Flipper")){const x=bt(r,"Geom"),v=x?L(x,"radius"):0,A=L(r,"flipper:maxRotation"),O=t.createEntity();t.addComponent(O,new D(l[0],l[1],l[2])),t.addComponent(O,new K(v)),C!==null&&t.addComponent(O,new Tt(C)),S&&t.addComponent(O,new rt(l[0],l[1],l[2],null,Mt)),d[r.name]=O;const B=b(O,"flipper",f||"#ff0000");Object.assign(B,{length:L(r,"flipper:length"),restAngle:L(r,"flipper:restAngle"),maxRotation:Math.abs(A),sign:Math.sign(A),angularVelocity:L(r,"flipper:angularVelocity"),rotation:0,currentAngularVelocity:0,pressed:!1,tip:null}),a.flippers.push(B);const I=bt(r,"Tip");if(I){const F=t.createEntity();t.addComponent(F,new D(l[0],l[1],l[2])),t.addComponent(F,new K(v)),g!==null&&t.addComponent(F,new gt(g)),L(I,"cable:linkable")&&t.addComponent(F,new rt(l[0],l[1],l[2],null,Mt));const R=b(F,"tip",f||"#ff0000");R.flipper=B,B.tip=R,a.tips.push(R)}}}const h=bt(i,"CablePath"),y=[];for(const r of Et(h,"cablePath:joints")){const u=e.GetPrimAtPath(r),l=d[Et(u,"physics:body0")[0].split("/").pop()],f=d[Et(u,"physics:body1")[0].split("/").pop()],g=L(u,"localPos0"),C=L(u,"localPos1"),S=t.createEntity();t.addComponent(S,$.fromLocal(t,l,f,L(u,"restLength"),new ht(g[0],g[1],g[2]),new ht(C[0],C[1],C[2]))),y.push(S)}return a.pathId=t.createEntity(),t.addComponent(a.pathId,new Y(t,y,[...L(h,"cablePath:linkTypes")],[...L(h,"cablePath:clockwise")],L(h,"cablePath:stiffnessPerUnitLength"),[...L(h,"cablePath:stored")],L(h,"cablePath:halfWidth"),L(h,"cablePath:dampingPerUnitLength"))),{world:t,game:a}}const V=e=>{var t;return G((t=e.radiusC)==null?void 0:t.radius,0)},et=e=>e.massC&&Number.isFinite(e.massC.mass)&&e.massC.mass>0?1/e.massC.mass:0,Z=e=>e.invInertiaTensor?G(e.invInertiaTensor[2][2],0):0,Q=e=>{var t;return G((t=e.frictionC)==null?void 0:t.mu,0)},Jt=e=>P.bodyById.get(e)??null,kt=e=>e.omega?ot(e.omega.z,0):0;function xt(e,t,n,o){(t!==0||n!==0)&&(e.pos.x+=t,e.pos.y+=n,e.vel&&(e.vel.x+=t/j,e.vel.y+=n/j)),o!==0&&e.quat&&(We(e.quat,o),e.omega&&(e.omega.z+=o/j))}function ue(e,t){var n,o,s;return e.jointEntities.length?t===0?((n=k.getComponent(e.jointEntities[0],$))==null?void 0:n.entityA)??null:t===e.linkTypes.length-1?((o=k.getComponent(e.jointEntities.at(-1),$))==null?void 0:o.entityB)??null:((s=k.getComponent(e.jointEntities[t-1],$))==null?void 0:s.entityB)??null:null}function pe(e,t){var n,o,s;return e.jointEntities.length?t===0?((n=k.getComponent(e.jointEntities[0],$))==null?void 0:n.attachmentPointA_world)??null:t===e.linkTypes.length-1?((o=k.getComponent(e.jointEntities.at(-1),$))==null?void 0:o.attachmentPointB_world)??null:((s=k.getComponent(e.jointEntities[t-1],$))==null?void 0:s.attachmentPointB_world)??null:null}function je(e,t,n){const o=Math.max(0,e??0);if(!(t>1e-9)||!(n>1e-9))return null;if(!(o>1e-9))return{fullLayers:0,partialLength:0,partialRadius:t};let s=o,a=0;for(;a<2048;){const i=t+a*n,d=2*Math.PI*i;if(s+1e-9>=d){s=Math.max(0,s-d),a++;continue}return{fullLayers:a,partialLength:s,partialRadius:i}}return{fullLayers:a,partialLength:0,partialRadius:t+a*n}}function Ne(e){const t=Math.max(0,2*Math.PI-(Number.isFinite(e)?Math.max(0,e):0));return t>=qt?0:1-t/qt}function qe(e,t,n,o){if(!(n>1e-9))return 0;const s=Math.max(0,(t==null?void 0:t.fullLayers)??0),a=2*n,i=e+a*s,d=e+a*(s+1),p=Math.max(0,Math.min(1,(Number.isFinite(o)?Math.max(0,o):0)/qt));return i+(d-i)*p}function Ve(){for(const a of P.bodies)a.overlay=null,a.sectors=[];if(!Ot(k))return;const e=z.layeringCollisionOverlayRadius!==!1,t=z.layeringCollisionOverlayRamp!==!1,n=z.layeringCollisionCircleSectors!==!1,o=new Map,s=new Map;for(const a of k.query([Y])){const i=k.getComponent(a,Y),d=Number.isFinite(i.cableHalfWidth)?Math.max(0,i.cableHalfWidth):0;if(!(d>1e-9))continue;const p=2*d;for(let m=0;m<i.linkTypes.length;m++){const M=i.linkTypes[m];if(!(M==="rolling"||M==="hybrid"||M==="hybrid-attachment"))continue;const w=Math.max(0,i.stored[m]??0),b=Jt(ue(i,m));if(w<=1e-9&&M!=="hybrid-attachment"||!b)continue;const h=b.pos,y=V(b);if(!(y>1e-9))continue;const r=je(w,y+d,p);if(!r||r.fullLayers===0&&r.partialLength<1e-9&&M!=="hybrid-attachment")continue;const u=y+p*r.fullLayers;let l=u;if(t&&r.partialLength>1e-9&&r.partialRadius>1e-9){const f=Ne(r.partialLength/r.partialRadius);f>1e-9&&(l=u+p*f)}if(e&&l>y+1e-9){const f=o.get(b);(!f||l>f.radius+1e-9)&&o.set(b,{radius:l,mu:Q(b)})}if(n){const f=pe(i,m);if(!f)continue;const g=f.x-h.x,C=f.y-h.y;if(g*g+C*C<=1e-12)continue;const S=!!i.cw[m],x=M==="hybrid"?Math.atan2(C,g)+(S?1:-1)*Qt*(y/r.partialRadius):Math.atan2(C,g),v=r.partialLength/r.partialRadius,A=r.fullLayers===0&&M==="hybrid-attachment",O=A?Math.max(v,Qt):v,B=A?y+2*d:qe(y,r,d,O);if(!(B>y+1e-9))continue;const I=s.get(b)??[];I.push({radius:B,startAngle:x,endAngle:S?x-O:x+O,cw:S,mu:Q(b)}),s.set(b,I)}}}for(const[a,i]of o)a.overlay=i;for(const[a,i]of s)a.sectors=i.filter(d=>Number.isFinite(d.radius)&&d.radius>1e-9)}function dt(e){const t=V(e);return e.overlay&&Number.isFinite(e.overlay.radius)?Math.max(t,e.overlay.radius):t}function ye(e){const t=V(e),n=Q(e);return e.overlay&&Number.isFinite(e.overlay.radius)&&e.overlay.radius>t+1e-9?{radius:e.overlay.radius,mu:Number.isFinite(e.overlay.mu)?Math.max(0,e.overlay.mu):n}:{radius:t,mu:n}}function he(e){let t=dt(e);for(const n of e.sectors)Number.isFinite(n.radius)&&(t=Math.max(t,n.radius));return t}function me(e){const t=Math.hypot(e.x,e.y);return t<=1e-6?{x:1,y:0}:{x:e.x/t,y:e.y/t}}function _e(e,t){const n=me(t),o=ye(e),s=o.radius;let a=s,i={x:n.x*s,y:n.y*s},d=o.mu;const p=Math.atan2(n.y,n.x);for(const m of e.sectors){if(!(m.radius>s+1e-9))continue;const M=Number.isFinite(m.mu)?Math.max(0,m.mu):o.mu;fe(p,m.startAngle,m.endAngle,m.cw===!0)&&m.radius>a+1e-9&&(a=m.radius,i={x:n.x*a,y:n.y*a},d=M);for(const w of[m.startAngle,m.endAngle]){const b={x:Math.cos(w)*m.radius,y:Math.sin(w)*m.radius},h=b.x*n.x+b.y*n.y;h>a+1e-9&&(a=h,i=b,d=M)}}return{baseRadius:s,projection:a,offset:i,friction:d}}function ct(e,t,n){if(n)return _e(e,t);const o=me(t),s=ye(e);return{baseRadius:s.radius,projection:s.radius,offset:{x:o.x*s.radius,y:o.y*s.radius},friction:s.mu}}function ee(e,t){const n=Jt(e);if(!n)return{x:t.x,y:t.y};const o=n.pos,s=n.quat?mt(n.quat):0,a=n.linkC,i=(a==null?void 0:a.prevCableAttachmentTimePos)??o,d=a!=null&&a.prevCableAttachmentTimeOrientation?mt(a.prevCableAttachmentTimeOrientation):s,p=t.x-i.x,m=t.y-i.y,M=Math.cos(-d),w=Math.sin(-d),b=p*M-m*w,h=p*w+m*M,y=Math.cos(s),r=Math.sin(s);return{x:o.x+b*y-h*r,y:o.y+b*r+h*y}}function ze(){const e=new Map;for(const t of k.query([Y])){const n=k.getComponent(t,Y),o=Number.isFinite(n.cableHalfWidth)?Math.max(0,n.cableHalfWidth):0;if(o>1e-9)for(const s of n.jointEntities){const a=k.getComponent(s,$);if(!a)continue;const i=ee(a.entityA,a.attachmentPointA_world),d=ee(a.entityB,a.attachmentPointB_world),p=e.get(s);(!p||o>p.halfWidth)&&e.set(s,{halfWidth:o,a:i,b:d,entityA:a.entityA,entityB:a.entityB})}}return[...e.values()]}function He(e,t,n,o){const s=t.x-e.x,a=t.y-e.y,i=o.x-n.x,d=o.y-n.y,p=s*d-a*i;if(Math.abs(p)<=1e-9)return!1;const m=n.x-e.x,M=n.y-e.y,w=(m*d-M*i)/p,b=(m*a-M*s)/p;if(!Number.isFinite(w)||!Number.isFinite(b))return!1;const h=Math.min(.49,1e-4/Math.max(Math.hypot(s,a),1e-9)),y=Math.min(.49,1e-4/Math.max(Math.hypot(i,d),1e-9));return w>h&&w<1-h&&b>y&&b<1-y}function ne(e,t,n,o,s){if(!e.length||o===s)return 0;let a=0;for(const i of e)i.halfWidth>1e-9&&(i.entityA===o||i.entityB===o||i.entityA===s||i.entityB===s||He(t,n,i.a,i.b)&&(a=Math.max(a,i.halfWidth)));return a}function Lt(e,t,n,o){if(!(o>0))return 0;const s=et(e),a=Z(e),i=J(t,n),d=s+a*i*i;if(d<=1e-12)return 0;const p=o/d;return xt(e,s>0?n.x*s*p:0,s>0?n.y*s*p:0,a>0&&e.quat?a*i*p:0),p}function $e(e,t,n,o,s,a){if(!(a>0))return 0;const i=et(e),d=et(n),p=Z(e),m=Z(n),M=J(t,s),w=J(o,s),b=i+d+p*M*M+m*w*w;if(b<=1e-12)return 0;const h=a/b;return xt(e,i>0?-s.x*i*h:0,i>0?-s.y*i*h:0,p>0&&e.quat?-p*M*h:0),xt(n,d>0?s.x*d*h:0,d>0?s.y*d*h:0,m>0&&n.quat?m*w*h:0),h}function Je(e,t,n,o){const s={x:e.x-t.x,y:e.y-t.y},a=o.x-n.x,i=o.y-n.y,d=Math.hypot(a,i),p={x:-i/d,y:a/d},m=Math.hypot(s.x,s.y);let M=m*m<1e-9?{...p}:{x:s.x/m,y:s.y/m};return s.x*p.x+s.y*p.y<0&&(M={...p}),M}const Vt=e=>e.restAngle+e.sign*e.rotation,Xt=e=>({x:e.pos.x+Math.cos(Vt(e))*e.length,y:e.pos.y+Math.sin(Vt(e))*e.length});function Xe(){const e=P.contacts;e.border.length=0,e.obstacle.length=0,e.flipper.length=0,e.ballBall.length=0;const t=new Set,n=P.grabbedBall,o=Ot(k),s=o&&z.layeringCollisionSectorSolvers!==!1,a=o&&z.layeringCollisionPinchShare!==!1,i=a?ze():null,d=m=>s?he(m):dt(m),p=P.border;for(let m=0;m<P.balls.length;m++){const M=P.balls[m],w=M.pos;for(let b=0;b<p.points.length;b++){const h=p.points[b],y=p.points[(b+1)%p.points.length],r=te(w,h,y),u=(w.x-r.x)**2+(w.y-r.y)**2,l=d(M);if(u>(l+1e-9)**2)continue;const f=Je(w,r,h,y),g=ct(M,{x:-f.x,y:-f.y},s),C=Math.sqrt(u),S=g.projection-C;if(S<=0)continue;const x=Lt(M,g.offset,f,S);e.border.push({ball:M,normal:f,lambda:x,offset:g.offset,ballFriction:g.friction,restitution:p.restitution,friction:p.friction})}for(const b of P.obstacles){const h={x:w.x-b.pos.x,y:w.y-b.pos.y},y=h.x*h.x+h.y*h.y;if(y<=1e-12)continue;const r=Math.sqrt(y);h.x/=r,h.y/=r;const u=a&&M.linkC&&b.linkC?ne(i,w,b.pos,M.id,b.id):0,l=u>1e-9?2*u:0;if(r>d(M)+d(b)+l+1e-9)continue;let f=ct(M,{x:-h.x,y:-h.y},s),g=ct(b,h,s),C=!1;if(u>1e-9){C=!0;const B=dt(M)+u,I=dt(b)+u;f={...f,projection:B,offset:{x:-h.x*B,y:-h.y*B}},g={...g,projection:I,offset:{x:h.x*I,y:h.y*I}}}const S=f.projection+g.projection;if(r>S+1e-9)continue;const x=S-r;if(x<=0)continue;const v=Lt(M,f.offset,h,x),A=r<=V(M)+V(b)+1e-9;e.obstacle.push({ball:M,obs:b,direction:h,rawHit:A,lambda:v,ballOffset:f.offset,ballFriction:f.friction,obstacleRadius:g.projection,obstacleFriction:g.friction,pinchShared:C,ballRadius:f.projection});const O=`${M.id}:${b.id}`;A&&t.add(O),A&&!P.activePairs.has(O)&&M!==n&&P.scoredBalls.add(M)}for(const b of P.flippers){const h=Xt(b),y=te(w,b.pos,h),r={x:w.x-y.x,y:w.y-y.y},u=r.x*r.x+r.y*r.y;if(u<=1e-12)continue;const l=Math.sqrt(u);r.x/=l,r.y/=l;const f=d(b);if(l>d(M)+f+1e-9)continue;const g=ct(M,{x:-r.x,y:-r.y},s),C=g.projection+f;if(l>C+1e-9)continue;const S=C-l;if(S<=0)continue;const x=Lt(M,g.offset,r,S);e.flipper.push({ball:M,flipper:b,normal:r,point:y,offset:g.offset,ballFriction:g.friction,lambda:x})}for(let b=m+1;b<P.balls.length;b++){const h=P.balls[b],y={x:h.pos.x-w.x,y:h.pos.y-w.y},r=y.x*y.x+y.y*y.y;if(r<=1e-12)continue;const u=Math.sqrt(r);y.x/=u,y.y/=u;const l=a&&M.linkC&&h.linkC?ne(i,w,h.pos,M.id,h.id):0,f=l>1e-9?2*l:0;if(u>d(M)+d(h)+f+1e-9)continue;let g=ct(M,y,s),C=ct(h,{x:-y.x,y:-y.y},s),S=!1;if(l>1e-9){S=!0;const O=dt(M)+l,B=dt(h)+l;g={...g,projection:O,offset:{x:y.x*O,y:y.y*O}},C={...C,projection:B,offset:{x:-y.x*B,y:-y.y*B}}}const x=g.projection+C.projection;if(u>x+1e-9)continue;const v=x-u;if(v<=0)continue;const A=$e(M,g.offset,h,C.offset,y,v);e.ballBall.push({a:M,b:h,normal:y,lambda:A,penetration:v,radiusA:g.projection,radiusB:C.projection,offsetA:g.offset,offsetB:C.offset,frictionA:g.friction,frictionB:C.friction,pinchShared:S})}}P.activePairs=t}function De(){for(const e of P.contacts.obstacle){if(e.rawHit===!0)continue;const{ball:t,obs:n,direction:o}=e,s=Math.hypot(o.x,o.y);if(s*s<=1e-12)continue;const a={x:o.x/s,y:o.y/s},i=e.ballOffset??{x:-a.x*V(t),y:-a.y*V(t)},d={x:a.x*G(e.obstacleRadius,V(n)),y:a.y*G(e.obstacleRadius,V(n))},p=(q,X)=>{if(!q.quat||!q.prevQuat)return{x:X.x,y:X.y};const nt=mt(q.prevQuat)-mt(q.quat),U=Math.cos(nt),yt=Math.sin(nt);return{x:X.x*U-X.y*yt,y:X.x*yt+X.y*U}},m=t.prevPos??t.pos,M=n.prevPos??n.pos,w=p(t,i),b=p(n,d),h=t.pos.x+i.x-(m.x+w.x)-(n.pos.x+d.x-(M.x+b.x)),y=t.pos.y+i.y-(m.y+w.y)-(n.pos.y+d.y-(M.y+b.y)),r=h*a.x+y*a.y,u=h-r*a.x,l=y-r*a.y,f=Math.hypot(u,l);if(f<=1e-9)continue;const g={x:-u/f,y:-l/f},C=et(t),S=et(n),x=Z(t),v=Z(n),A=J(i,g),O=J(d,g),B=C+S+x*A*A+v*O*O;if(B<=1e-12)continue;const I=.5*(G(e.ballFriction,Q(t))+G(e.obstacleFriction,Q(n)));if(I<=0)continue;const F=I*Math.max(0,ot(e.lambda,0));if(F<=1e-12)continue;const R=Math.min(f/B,F);if(R<=1e-12)continue;const W=g.x*R,N=g.y*R;xt(t,C>0?W*C:0,C>0?N*C:0,x>0&&t.quat?(i.x*N-i.y*W)*x:0),xt(n,S>0?-W*S:0,S>0?-N*S:0,v>0&&n.quat?(d.x*-N-d.y*-W)*v:0)}}const tt=(e,t,n)=>({x:e.x-t*n.y,y:e.y+t*n.x});function oe(e,t,n,o,s,a,i,d){var B;if(!e.vel||!e.omega)return;const p=et(e),m=Z(e);if(p===0&&m===0)return;const M=.5*(pt((B=e.restitutionC)==null?void 0:B.restitution,0)+pt(o,0)),w=.5*(G(a,Q(e))+G(s,0)),h=Ot(k)&&z.layeringVelocityContactOffset!==!1&&d&&Number.isFinite(d.x)&&Number.isFinite(d.y)?d:{x:-t.x*V(e),y:-t.y*V(e)},y=tt(e.vel,e.omega.z,h),r=(y.x-n.x)*t.x+(y.y-n.y)*t.y;let u=0;if(r<0){const I=J(h,t),F=p+m*I*I;F>1e-9&&(u=-(1+M)*r/F,e.vel.x+=t.x*u*p,e.vel.y+=t.y*u*p,e.omega.z+=I*u*m)}const l=j>1e-9?ot(i,0)/j:0,f=u+l,g=tt(e.vel,e.omega.z,h),C=g.x-n.x,S=g.y-n.y,x=C*t.x+S*t.y,v=C-x*t.x,A=S-x*t.y,O=Math.hypot(v,A);if(w>0&&O>1e-9){const I={x:v/O,y:A/O},F=J(h,I),R=p+m*F*F;if(R>1e-9){const W=Math.max(-w*f,Math.min(-O/R,w*f));e.vel.x+=I.x*W*p,e.vel.y+=I.y*W*p,e.omega.z+=F*W*m}}}function Ge(){const e=z.enableLayering!==!1&&z.layeringObstacleRawHitFilter!==!1;for(const t of P.contacts.obstacle){const{ball:n,obs:o,direction:s}=t;if(e&&t.rawHit===!1||!n.vel||!n.massC||!o.radiusC||o.pushVel===void 0)continue;const a=V(n),i=V(o),d=o.pushVel,p=kt(n),m=kt(o),M=Number.isFinite(t.obstacleFriction)?Math.max(0,t.obstacleFriction):Q(o),w=Number.isFinite(t.ballFriction)?Math.max(0,t.ballFriction):0,b=Math.max(0,.5*(M+w)),h={x:-s.y,y:s.x};let y=0;m!==0&&(y=-m*s.y*i*h.x+m*s.x*i*h.y);const r={x:n.vel.x+p*s.y*a,y:n.vel.y-p*s.x*a},u=r.x*h.x+r.y*h.y-y;let l=0;Math.abs(u)>1e-9&&b!==0&&(l=-Math.sign(u));let f={x:s.x+h.x*b*l,y:s.y+h.y*b*l};const g=Math.hypot(f.x,f.y);if(f={x:f.x/g,y:f.y/g},n.vel.x+=f.x*d,n.vel.y+=f.y*d,b>0){const C=(f.x*h.x+f.y*h.y)*d;if(Math.abs(C)>1e-9){const S=h.x*C*n.massC.mass,x=h.y*C*n.massC.mass,v=Z(n);n.omega&&v>0&&(n.omega.z+=(-s.x*a*x- -s.y*a*S)*v);const A=Z(o);o.omega&&A>0&&(o.omega.z+=(s.x*i*-x-s.y*i*-S)*A)}}}}function Ue(){var e,t;for(const n of P.contacts.obstacle){if(n.rawHit===!0)continue;const{ball:o,obs:s,direction:a}=n;if(!Number.isFinite(a.x)||!Number.isFinite(a.y)||!o.vel||!o.omega)continue;const i=et(o),d=et(s),p=Z(o),m=Z(s);if(i===0&&d===0&&p===0&&m===0)continue;const M=n.ballOffset??{x:-a.x*V(o),y:-a.y*V(o)},w=Number.isFinite(n.obstacleRadius)?Math.max(0,n.obstacleRadius):V(s),b={x:a.x*w,y:a.y*w},h=.5*(pt((e=o.restitutionC)==null?void 0:e.restitution,0)+pt((t=s.restitutionC)==null?void 0:t.restitution,0)),y=.5*(G(n.ballFriction,Q(o))+G(n.obstacleFriction,Q(s))),r=tt(o.vel,o.omega.z,M),u=s.vel??{x:0,y:0},l=tt(u,kt(s),b),f=(r.x-l.x)*a.x+(r.y-l.y)*a.y,g=J(M,a),C=J(b,a),S=i+d+p*g*g+m*C*C;let x=0;f<0&&S>1e-9&&(x=-(1+h)*f/S,i>0&&(o.vel.x+=a.x*x*i,o.vel.y+=a.y*x*i),d>0&&s.vel&&(s.vel.x-=a.x*x*d,s.vel.y-=a.y*x*d),p>0&&(o.omega.z+=g*x*p),m>0&&s.omega&&(s.omega.z+=C*-x*m));const v=Math.max(0,x+(j>1e-9?ot(n.lambda,0)/j:0)),A=tt(o.vel,o.omega.z,M),O=tt(u,kt(s),b),B=A.x-O.x,I=A.y-O.y,F=B*a.x+I*a.y,R=B-F*a.x,W=I-F*a.y,N=Math.hypot(R,W);if(y<=0||N<=1e-9)continue;const q={x:R/N,y:W/N},X=J(M,q),nt=J(b,q),U=i+d+p*X*X+m*nt*nt;if(U<=1e-9)continue;const yt=y*v,lt=Math.max(-yt,Math.min(-N/U,yt));i>0&&(o.vel.x+=q.x*lt*i,o.vel.y+=q.y*lt*i),d>0&&s.vel&&(s.vel.x-=q.x*lt*d,s.vel.y-=q.y*lt*d),p>0&&(o.omega.z+=X*lt*p),m>0&&s.omega&&(s.omega.z+=nt*-lt*m)}}function Ye(){var e,t;for(const n of P.contacts.ballBall){const{a:o,b:s,normal:a}=n;if(!o.vel||!s.vel||!o.omega||!s.omega)continue;const i=et(o),d=et(s),p=Z(o),m=Z(s);if(i===0&&d===0&&p===0&&m===0)continue;const M=.5*(pt((e=o.restitutionC)==null?void 0:e.restitution,0)+pt((t=s.restitutionC)==null?void 0:t.restitution,0)),w=.5*(G(n.frictionA,Q(o))+G(n.frictionB,Q(s))),b=n.offsetA,h=n.offsetB,y=tt(o.vel,o.omega.z,b),r=tt(s.vel,s.omega.z,h),u=(y.x-r.x)*a.x+(y.y-r.y)*a.y,l=J(b,a),f=J(h,a),g=i+d+p*l*l+m*f*f;let C=0;u<0&&g>1e-9&&(C=-(1+M)*u/g,i>0&&(o.vel.x+=a.x*C*i,o.vel.y+=a.y*C*i),d>0&&(s.vel.x-=a.x*C*d,s.vel.y-=a.y*C*d),p>0&&(o.omega.z+=l*C*p),m>0&&(s.omega.z+=f*-C*m));const S=Math.max(0,C+(j>1e-9?ot(n.lambda,0)/j:0)),x=tt(o.vel,o.omega.z,b),v=tt(s.vel,s.omega.z,h),A=x.x-v.x,O=x.y-v.y,B=A*a.x+O*a.y,I=A-B*a.x,F=O-B*a.y,R=Math.hypot(I,F);if(w<=0||R<=1e-9)continue;const W={x:I/R,y:F/R},N=J(b,W),q=J(h,W),X=i+d+p*N*N+m*q*q;if(X<=1e-9)continue;const nt=w*S,U=Math.max(-nt,Math.min(-R/X,nt));i>0&&(o.vel.x+=W.x*U*i,o.vel.y+=W.y*U*i),d>0&&(s.vel.x-=W.x*U*d,s.vel.y-=W.y*U*d),p>0&&(o.omega.z+=N*U*p),m>0&&(s.omega.z+=q*-U*m)}}function Ze(){var e;for(const t of P.contacts.border)oe(t.ball,t.normal,{x:0,y:0},t.restitution,t.friction,t.ballFriction,t.lambda,t.offset);for(const t of P.contacts.flipper){const n=t.flipper,o=n.currentAngularVelocity,s={x:t.point.x-n.pos.x,y:t.point.y-n.pos.y},a={x:-o*s.y,y:o*s.x};n.restitutionC&&oe(t.ball,t.normal,a,n.restitutionC.restitution,(e=n.tip)!=null&&e.frictionC?n.tip.frictionC.mu:null,t.ballFriction,t.lambda,t.offset)}}function Qe(){for(const e of P.flippers){const t=e.rotation;e.rotation=e.pressed?Math.min(e.rotation+j*e.angularVelocity,e.maxRotation):Math.max(e.rotation-j*e.angularVelocity,0),e.currentAngularVelocity=j>1e-6?e.sign*(e.rotation-t)/j:0}}function Ke(){for(const e of P.tips){const t=Xt(e.flipper);e.pos.x=t.x,e.pos.y=t.y}}function ie(e){let t=null,n=e?-1/0:1/0;for(const o of P.flippers)Number.isFinite(o.pos.x)&&(e&&o.pos.x>n||!e&&o.pos.x<n)&&(n=o.pos.x,t=o);return t?(t.pressed=!0,!0):!1}function tn(e){const t=P.border.points;let n=!1;if(P.flippers.length&&(Pt(e,t[0],t[1])&&Pt(e,t[1],t[2])?n=ie(!0):Pt(e,t[5],t[6])&&Pt(e,t[6],t[7])&&(n=ie(!1))),!n)for(const o of P.flippers)(e.x-o.pos.x)**2+(e.y-o.pos.y)**2<o.length**2&&(o.pressed=!0)}function en(e){let t=null,n=1/0;for(const o of P.flippers){if(!o.pressed)continue;const s=(e.x-o.pos.x)**2+(e.y-o.pos.y)**2;s<n&&(n=s,t=o)}t&&(t.pressed=!1)}function se(e){if(P.flippers.length<2)return null;const[t,n]=P.flippers,o=t.pos.x<n.pos.x;return e==="ArrowLeft"?o?t:n:o?n:t}function Wt(e){const t=H.getBoundingClientRect(),n=t.height/zt;return{x:(e.clientX-t.left)/n,y:(t.bottom-e.clientY)/n}}function nn(e,t){const n=k.createEntity();k.addComponent(n,new D(t.x,t.y)),k.addComponent(n,new rt(t.x,t.y));const o=k.createEntity();k.addComponent(o,new $(e.id,n,Re,e.pos,new ht(t.x,t.y,0)));const s=k.createEntity();k.addComponent(s,new Y(k,[o],["attachment","attachment"],[!0,!0],Te)),P.grab={ptr:n,joint:o,path:s,ball:e,pos:k.getComponent(n,D).pos},P.grabbedBall=e,Dt(!1)}function xe(){const{ptr:e,joint:t,path:n,ball:o}=P.grab;o.vel&&o.prevPos&&(o.vel.x=(o.pos.x-o.prevPos.x)/j,o.vel.y=(o.pos.y-o.prevPos.y)/j),k.destroyEntity(n),k.destroyEntity(t),k.destroyEntity(e),P.grab=null,P.grabbedBall=null}function Dt(e){st=e,$t.textContent=st?"Resume":"Pause",st||(ut=performance.now())}let it=null;function _t(){if(!(it||z.scoreBounceSoundEnabled!==!0))try{it=new(window.AudioContext||window.webkitAudioContext)}catch{it=null}}function be(){if(!(z.scoreBounceSoundEnabled!==!0||!it))try{const e=it.createOscillator(),t=it.createGain(),n=it.currentTime;e.type="triangle",e.frequency.setValueAtTime(520,n),e.frequency.exponentialRampToValueAtTime(880,n+.08),t.gain.setValueAtTime(.08,n),t.gain.exponentialRampToValueAtTime(1e-4,n+.14),e.connect(t),t.connect(it.destination),e.start(n),e.stop(n+.15)}catch{}}function ge(){Qe(),Ke(),P.scoredBalls.clear(),P.frame++,re.stepPhysics(k,j),Ve(),Xe(),De(),Ge(),Ue(),Ye(),Ze(),P.scoredBalls.size&&(P.score+=P.scoredBalls.size,be())}const Gt=()=>performance.now()*.001;function on(e){const t=/^#?([0-9a-f]{6})$/i.exec(e??""),n=t?[parseInt(t[1].slice(0,2),16),parseInt(t[1].slice(2,4),16),parseInt(t[1].slice(4),16)]:[255,160,40],[o,s,a]=n,i=Math.max(o,s,a),d=Math.min(o,s,a);let p=0;if(i!==d){const m=i-d;p=i===o?(s-a)/m%6:i===s?(a-o)/m+2:(o-s)/m+4,p=(p*60+360)%360}return p>=170&&p<=260?{core:[80,190,255],hot:[195,240,255],deep:[60,115,245]}:{core:[255,152,44],hot:[255,222,128],deep:[255,92,22]}}const jt=(e,t)=>`rgba(${e[0]}, ${e[1]}, ${e[2]}, ${t})`;function sn(e){const{obs:t,ball:n,direction:o,lambda:s}=e,a=P.fx,i=o,d=V(t),p=Math.max(.008,d*.5),m=Math.max(.7,Math.min(2.8,.85+.2*t.pushVel+.32*Math.sqrt(Math.max(0,ot(s,0))+1e-9))),M=Math.PI/7+Math.random()*.16,w=Math.atan2(i.y,i.x);a.wobble.set(t.id,{start:Gt(),life:.1,amp:Math.max(.0038,Math.min(.0088,d*.34))*Math.max(.7,Math.min(1.45,.76+.25*m)),dx:i.x,dy:i.y,freq:16+Math.random()*8,phase:Math.random()*Math.PI*2});const b=Array.from({length:Math.max(8,Math.min(16,Math.round(8+m*2+Math.random()*2)))},()=>{const f=Math.random()<.18;return{offset:(Math.random()*2-1)*M,lengthScale:f?.24+Math.random()*.28:.78+Math.random()*.62,widthScale:.7+Math.random()*.75,alphaScale:.52+Math.random()*.36,surface:.01+Math.random()*.15,inward:f,inwardScale:.5+Math.random()*.4,flicker:Math.random()*Math.PI*2,hot:Math.random()<.52}}),h=t.pos.x+i.x*(d+p*.03),y=t.pos.y+i.y*(d+p*.03),r=Array.from({length:Math.max(6,Math.min(14,Math.round(6+m*3+Math.random()*2)))},()=>{const f=w+(Math.random()*2-1)*M*1.2,g=(.2+Math.random()*.5)*(.45+.5*m);return{x:h,y,vx:Math.cos(f)*g,vy:Math.sin(f)*g,age:0,life:.1+Math.random()*.24,width:.7+Math.random()*1.3,hot:Math.random()<.5}}),u={x:-i.y,y:i.x},l=Array.from({length:3+Math.floor(Math.random()*2)},()=>{const f=Math.random()<.5?-1:1,g=.85+Math.random()*.55,C=-.18+Math.random()*.26;let S=i.x*C+u.x*g*f,x=i.y*C+u.y*g*f;const v=Math.hypot(S,x);S/=v,x/=v;const A=(.42+Math.random()*.52)*(.8+.22*m);return{x:n.pos.x-i.x*V(n),y:n.pos.y-i.y*V(n),vx:S*A,vy:x*A,age:0,life:.16+Math.random()*.1,width:1.8+Math.random()*1.2}});a.bursts.push({x:t.pos.x,y:t.pos.y,dirX:i.x,dirY:i.y,bumperRadius:d,effectRadius:p,age:0,life:.52+Math.random()*.2,spread:M,maxRayLength:.035+.05*m,palette:on(t.color),rays:b,sparks:r,ballSparks:l}),a.bursts.length>80&&a.bursts.splice(0,a.bursts.length-80)}function an(e){const t=P.fx.wobble.get(e);if(!t)return null;const n=Gt()-t.start;if(n<0)return null;if(n>=t.life)return P.fx.wobble.delete(e),null;const o=Math.min(1,n/t.life),s=(1-o)**2,a=Math.sin(2*Math.PI*t.freq*n+t.phase),i=t.amp*s*a+t.amp*.24*Math.exp(-48*n),d=Math.max(-.22,Math.min(.22,.14*s*Math.sin(2*Math.PI*t.freq*n+t.phase+.9)));return{x:t.dx*i,y:t.dy*i,stretch:d}}let _=1,Me=0;const T=e=>e*_,E=e=>Me-e*_,Nt=e=>Number.isFinite(e)&&e>1e-9?Math.max(.75,2*e*_):Math.max(1,2*_/250);function rn(e,t,n,o,s){const a=t.x-e.x,i=t.y-e.y,d=Math.hypot(a,i);if(d<=1e-6)return;const p=Math.max(n-d,0)*s;c.beginPath();for(let m=0;m<=20;m++){const M=m/20,w=p*4*M*(1-M);let b=e.x+a*M,h=e.y+i*M-w;for(const y of o){const r=b-y.x,u=h-y.y,l=r*r+u*u;if(l<y.r*y.r){const f=Math.sqrt(l);f>1e-9?(b+=r/f*(y.r-f),h+=u/f*(y.r-f)):(b=y.x,h=y.y-y.r)}}m===0?c.moveTo(T(b),E(h)):c.lineTo(T(b),E(h))}c.stroke()}function ln(){const e=P.fx;if(z.renderBumperHitFx!==!0){e.bursts.length=0,e.pairs.clear(),e.wobble.clear();return}const t=new Set;for(const i of P.contacts.obstacle){if(i.rawHit===!1||!(i.obs.pushVel>1e-9))continue;const d=`${i.ball.id}:${i.obs.id}`;t.add(d),e.pairs.has(d)||sn(i)}if(e.pairs=t,!e.bursts.length)return;const n=Gt();e.last??(e.last=n);const o=Math.min(Math.max(n-e.last,0),.05)*2;e.last=n;const s=Math.exp(-6.5*o);for(const i of e.bursts){i.age+=o;for(const d of["sparks","ballSparks"])i[d]=i[d].filter(p=>(p.age+=o,p.age>=p.life?!1:(p.x+=p.vx*o,p.y+=p.vy*o,p.vx*=s,p.vy*=s,d==="sparks"&&(p.vy-=.45*o),!0)))}e.bursts=e.bursts.filter(i=>i.age<i.life||i.sparks.length||i.ballSparks.length);const a=Math.max(.8,_/250);c.save(),c.globalCompositeOperation="lighter",c.lineCap="round",c.lineJoin="round";for(const i of e.bursts){const d=Math.min(1,i.age/i.life),p=Math.max(0,1-d),m=Math.atan2(i.dirY,i.dirX),M=i.maxRayLength*(.28+.95*d),w=i.bumperRadius+i.effectRadius*.02,b=i.x+i.dirX*w,h=i.y+i.dirY*w;if(p>0){const y=(r,u)=>[T(b+Math.cos(r)*u),E(h+Math.sin(r)*u)];for(const[r,u,l,f]of[[i.palette.deep,.16,1,M],[i.palette.core,.24,.52,M*.58]])c.fillStyle=jt(r,u*p),c.beginPath(),c.moveTo(T(b),E(h)),c.lineTo(...y(m-i.spread*l,f)),c.lineTo(...y(m+i.spread*l,f)),c.closePath(),c.fill();for(const r of i.rays){const u=m+r.offset*(1+.24*Math.sin(r.flicker+d*13)),l=i.bumperRadius+i.effectRadius*r.surface,f=i.x+Math.cos(u)*l,g=i.y+Math.sin(u)*l,C=M*r.lengthScale;let S=f+Math.cos(u)*C,x=g+Math.sin(u)*C;if(r.inward){const v=Math.max(i.bumperRadius*.15,l-C*r.inwardScale);S=i.x+Math.cos(u)*v,x=i.y+Math.sin(u)*v}c.strokeStyle=jt(r.hot?i.palette.hot:i.palette.core,r.alphaScale*p),c.lineWidth=Math.max(.65,1.1*r.widthScale*a*(.6+p)),c.beginPath(),c.moveTo(T(f),E(g)),c.lineTo(T(S),E(x)),c.stroke()}}for(const y of i.sparks){const r=Math.max(0,1-y.age/y.life);c.strokeStyle=jt(y.hot?i.palette.hot:i.palette.core,(y.hot?.65:.5)*r),c.lineWidth=Math.max(.55,y.width*a*(.4+r)),c.beginPath(),c.moveTo(T(y.x-y.vx*(.03+.02*r)),E(y.y-y.vy*(.03+.02*r))),c.lineTo(T(y.x),E(y.y)),c.stroke()}for(const y of i.ballSparks){const r=Math.max(0,1-y.age/y.life),u=T(y.x-y.vx*(.035+.02*r)),l=E(y.y-y.vy*(.035+.02*r));c.strokeStyle=`rgba(165, 173, 184, ${.86*r})`,c.lineWidth=Math.max(1,y.width*a*(.95+r)),c.beginPath(),c.moveTo(u,l),c.lineTo(T(y.x),E(y.y)),c.stroke(),c.strokeStyle=`rgba(242, 246, 255, ${.98*r})`,c.lineWidth=Math.max(.8,y.width*a*(.52+r*.58)),c.beginPath(),c.moveTo(u,l),c.lineTo(T(y.x),E(y.y)),c.stroke()}}c.restore()}function cn(){var M,w,b,h,y,r;const e=window.devicePixelRatio||1,t=Math.round(H.clientWidth*e),n=Math.round(H.clientHeight*e);(H.width!==t||H.height!==n)&&(H.width=t,H.height=n),Me=H.height,_=H.height/zt,c.setTransform(1,0,0,1,0,0),c.clearRect(0,0,H.width,H.height);const o=Math.max(1,_/250),s=P.border.points;c.strokeStyle=P.border.color,c.lineWidth=5,c.beginPath(),c.moveTo(T(s[0].x),E(s[0].y));for(let u=1;u<=s.length;u++)c.lineTo(T(s[u%s.length].x),E(s[u%s.length].y));c.stroke();for(const u of P.flippers){const l=Vt(u),f=V(u);c.fillStyle=u.color,c.save(),c.translate(T(u.pos.x),E(u.pos.y)),c.rotate(-l),c.fillRect(0,-f*_,u.length*_,2*f*_),c.restore();for(const g of[u.pos,Xt(u)])c.beginPath(),c.arc(T(g.x),E(g.y),f*_,0,2*Math.PI),c.fill()}const a=k.query([rt,D,K]).map(u=>({x:k.getComponent(u,D).pos.x,y:k.getComponent(u,D).pos.y,r:k.getComponent(u,K).radius})),i=Ot(k)&&z.layeringRenderWraps!==!1,d=k.query([Y]);for(const u of d){const l=k.getComponent(u,Y);if(l.jointEntities.length<1)continue;const g=P.grab&&P.grab.path===u?"#888888":"#ffff00";c.lineWidth=Nt(l.cableHalfWidth);for(const C of l.jointEntities){const S=k.getComponent(C,$),x=S.attachmentPointA_world,v=S.attachmentPointB_world;c.strokeStyle=g,S.restLength>Math.hypot(v.x-x.x,v.y-x.y)+1e-6?(c.strokeStyle="orange",rn(x,v,S.restLength,a,.1)):(c.beginPath(),c.moveTo(T(x.x),E(x.y)),c.lineTo(T(v.x),E(v.y)),c.stroke())}}const p=(u,l,f,g,C,S)=>{if(!(g>1e-9))return;const x=i?u.cableHalfWidth??0:0;c.lineWidth=Nt(u.cableHalfWidth),c.strokeStyle=S;const v=Math.atan2(C.y-f.y,C.x-f.x),A=!!u.cw[l];let O=Math.max(0,u.stored[l]??0);if(!(O>1e-9))return;const B=2*x,I=g+x;for(let F=0;F<128&&O>1e-9;F++){const R=i?I+B*F:g,W=2*Math.PI*R,N=Math.min(O,W);if(c.beginPath(),N>=W-1e-6)c.arc(T(f.x),E(f.y),R*_,0,2*Math.PI);else{const q=Math.min(N/R,2*Math.PI-1e-4);c.arc(T(f.x),E(f.y),R*_,-v,-(A?v-q:v+q),!A)}if(c.stroke(),O-=N,!i||!(B>1e-12))break}};for(const u of d){const l=k.getComponent(u,Y);if(l.jointEntities.length<1)continue;const f=l.jointEntities,g=i?l.cableHalfWidth??0:0,C=P.grab&&P.grab.path===u,S=C?"#888888":"#ffff00";for(let v=1;v<l.linkTypes.length-1;v++){if(l.linkTypes[v]!=="rolling"&&l.linkTypes[v]!=="hybrid")continue;const A=k.getComponent(f[v-1],$),O=k.getComponent(f[v],$),B=(M=k.getComponent(A.entityB,D))==null?void 0:M.pos,I=(w=k.getComponent(A.entityB,K))==null?void 0:w.radius;if(!B||I===void 0)continue;const F=A.attachmentPointB_world,R=O.attachmentPointA_world,W=I+g,N=q=>q.attachmentPointA_world.distanceTo(q.attachmentPointB_world)>q.restLength+1e-6;c.lineWidth=Nt(l.cableHalfWidth),c.strokeStyle=N(A)&&N(O)?S:"orange",c.beginPath(),c.arc(T(B.x),E(B.y),W*_,-Math.atan2(F.y-B.y,F.x-B.x),-Math.atan2(R.y-B.y,R.x-B.x),!l.cw[v]),c.stroke()}const x=l.linkTypes.length;if(l.linkTypes[0]==="hybrid"){const v=k.getComponent(f[0],$),A=(b=k.getComponent(v.entityA,D))==null?void 0:b.pos,O=(h=k.getComponent(v.entityA,K))==null?void 0:h.radius;A&&O&&p(l,0,A,O,v.attachmentPointA_world,S)}if(l.linkTypes[x-1]==="hybrid"){const v=k.getComponent(f[x-2],$),A=(y=k.getComponent(v.entityB,D))==null?void 0:y.pos,O=(r=k.getComponent(v.entityB,K))==null?void 0:r.radius;A&&O>1e-6&&p(l,x-1,A,O,v.attachmentPointB_world,S)}}const m=[...P.obstacles,...P.balls];for(const u of m){const l=u.kind==="obstacle"?an(u.id):null,f=V(u);c.save(),c.translate(T(u.pos.x+((l==null?void 0:l.x)??0)),E(u.pos.y+((l==null?void 0:l.y)??0))),c.rotate(-(u.quat?mt(u.quat):0)),l&&Math.abs(l.stretch)>1e-6&&c.scale(Math.max(.72,1+l.stretch),Math.max(.72,1-l.stretch)),c.fillStyle=u.color,c.beginPath(),c.arc(0,0,f*_,0,2*Math.PI),c.fill(),u.quat&&(c.strokeStyle="#000",c.lineWidth=o,c.beginPath(),c.moveTo(0,0),c.lineTo(0,-f*_),c.stroke()),c.restore()}for(const u of d){const l=k.getComponent(u,Y);for(let f=0;f<l.linkTypes.length;f++){if(l.linkTypes[f]!=="hybrid"&&l.linkTypes[f]!=="hybrid-attachment")continue;const g=pe(l,f),C=ue(l,f),S=Jt(C);if(!g||!S)continue;if(c.beginPath(),l.linkTypes[f]==="hybrid-attachment"){c.fillStyle="#ff0000",c.arc(T(g.x),E(g.y),1.5*o,0,1.5*Math.PI),c.fill();continue}const x=i?l.cableHalfWidth??0:0,v=V(S)+x,A=Math.max(0,l.stored[f]??0),O=l.cw[f],B=Math.atan2(g.y-S.pos.y,g.x-S.pos.x);let I=v,F=A,R=0;for(;i&&2*x>1e-12&&R<128&&F>2*Math.PI*I+1e-9;)F-=2*Math.PI*I,R++,I=v+2*x*R;const W=i?F>1e-9&&I>1e-9?F/I:0:A/v,N=O?B-W:B+W;c.fillStyle="#ff0000",c.arc(T(S.pos.x+v*Math.cos(N)),E(S.pos.y+v*Math.sin(N)),1.5*o,0,2*Math.PI),c.fill()}}z.layeringRenderCollisionOverlays!==!1&&fn(o),ln()}function fn(e){c.save(),c.setLineDash([4,3]),c.lineWidth=Math.max(1,1.25*e),c.strokeStyle="rgba(0, 220, 255, 0.98)";for(const t of P.bodies)!t.overlay||!(t.overlay.radius>1e-9)||(c.beginPath(),c.arc(T(t.pos.x),E(t.pos.y),t.overlay.radius*_,0,2*Math.PI),c.stroke());c.setLineDash([]);for(const t of P.bodies)for(const n of t.sectors)c.fillStyle="rgba(255, 136, 0, 0.18)",c.strokeStyle="rgba(255, 136, 0, 0.95)",c.beginPath(),c.moveTo(T(t.pos.x),E(t.pos.y)),c.arc(T(t.pos.x),E(t.pos.y),n.radius*_,-n.startAngle,-n.endAngle,n.cw!==!0),c.closePath(),c.fill(),c.beginPath(),c.arc(T(t.pos.x),E(t.pos.y),n.radius*_,-n.startAngle,-n.endAngle,n.cw!==!0),c.stroke();c.setLineDash([3,2]),c.lineWidth=Math.max(1,1.75*e),c.strokeStyle="rgba(255, 40, 180, 0.95)";for(const t of P.contacts.ballBall)if(t.pinchShared)for(const[n,o]of[[t.a,t.radiusA],[t.b,t.radiusB]])c.beginPath(),c.arc(T(n.pos.x),E(n.pos.y),o*_,0,2*Math.PI),c.stroke();for(const t of P.contacts.obstacle)if(t.pinchShared)for(const[n,o]of[[t.ball,t.ballRadius],[t.obs,t.obstacleRadius]])c.beginPath(),c.arc(T(n.pos.x),E(n.pos.y),o*_,0,2*Math.PI),c.stroke();c.restore()}function dn(){const e=k.getComponent(P.pathId,Y),t=e?e.jointEntities.map(n=>{var o;return ot((o=k.getComponent(n,$))==null?void 0:o.constraintForceMagnitude,NaN).toFixed(3)}):[];ae.textContent=`dt: ${(j*1e3).toFixed(2)}ms | Speed: ${ce} | links: ${e?e.linkTypes.join(","):"-"}
joint forces [${t.join(", ")}] N`,Ee.textContent=P.score}function Pe(e){ut===0&&(ut=e);const t=(window._flipperSpeedScale??1)*(e-ut)/1e3;let n=0;if(t>=j)for(ut=e,ft=Math.min(ft+t,j*(window._flipperMaxSubSteps??Fe));ft>=j;){if((!st||(St||wt))&&(ge(),n+=j,St=!1),st&&!wt){ft=0;break}ft-=j}t>1e-6&&n>0&&(at.push(n/t),at.length>60&&at.shift()),++Le%10===0&&at.length&&(ce=`${(at.reduce((o,s)=>o+s,0)/at.length).toFixed(2)}x`),cn(),dn(),requestAnimationFrame(Pe)}function un(){const e=k.getComponent(P.pathId,Y);console.log(JSON.stringify({score:P.score,bodies:P.bodies.map(t=>{var n,o,s;return{id:t.id,kind:t.kind,x:t.pos.x,y:t.pos.y,vx:(n=t.vel)==null?void 0:n.x,vy:(o=t.vel)==null?void 0:o.y,omega:(s=t.omega)==null?void 0:s.z}}),path:e&&{linkTypes:e.linkTypes,cw:e.cw,stored:e.stored,joints:e.jointEntities.length,totalRestLength:e.totalRestLength}},null,1))}function pn(){const e=document.getElementById("flags");for(const t of Ht){const n=document.createElement("label"),o=document.createElement("input");o.type="checkbox",o.checked=z[t.key],o.id=`flag_${t.key}`,o.addEventListener("change",()=>{z[t.key]=o.checked,k.setResource(t.key,o.checked),t.key==="scoreBounceSoundEnabled"&&o.checked&&(_t(),be()),o.blur()}),n.append(o,` ${t.label}`),e.append(n)}}function Ce(){P!=null&&P.grab&&xe(),{world:k,game:P}=de(),ft=0,ut=0,at=[],Dt(!0),$t.textContent="Start"}function Ct(e,t){P.inputLog.push({frame:P.frame,clicks:e,releases:t})}function yn(){const e=P.inputLog.map(t=>`{ "frame": ${t.frame}, "clicks": ${JSON.stringify(t.clicks)}, "releases": ${JSON.stringify(t.releases)} }`);console.log("DEBUG_SCENARIO_DUMP",`{ "resources": ${JSON.stringify(k.resources)}, "inputLog": [${e.join(", ")}] }`)}function hn(){document.addEventListener("pointerdown",t=>{if(t.target.closest("#controls"))return;t.preventDefault(),_t();const n=Wt(t),o=.5*96/2.54/(H.getBoundingClientRect().height/zt);let s=null,a=1/0;for(const i of P.balls){const d=he(i)+o,p=(n.x-i.pos.x)**2+(n.y-i.pos.y)**2;p<=d*d&&p<a&&(s=i,a=p)}if(s){H.setPointerCapture(t.pointerId),nn(s,n);return}tn(n),Ct([n],[])}),H.addEventListener("pointermove",t=>{if(!P.grab)return;const n=Wt(t);P.grab.pos.x=n.x,P.grab.pos.y=n.y});const e=t=>{if(t.target.closest("#controls"))return;if(P.grab){xe();return}const n=Wt(t);en(n),Ct([],[n])};document.addEventListener("pointerup",e),document.addEventListener("pointercancel",e),window.addEventListener("keydown",t=>{if(_t(),t.target.tagName==="INPUT"||t.repeat)return;if(t.code==="Space"&&yn(),t.key==="ArrowLeft"||t.key==="ArrowRight"){t.preventDefault();const o=se(t.key);o&&(o.pressed=!0,Ct([{x:o.pos.x,y:o.pos.y}],[]))}const n=t.key.toLowerCase();(n==="s"||n==="t")&&(t.preventDefault(),wt=!0,st&&(St=!0))}),window.addEventListener("keyup",t=>{if(t.key==="ArrowLeft"||t.key==="ArrowRight"){const o=se(t.key);o&&(o.pressed=!1,Ct([],[{x:o.pos.x,y:o.pos.y}]))}const n=t.key.toLowerCase();(n==="s"||n==="t")&&(wt=!1)}),$t.addEventListener("click",()=>Dt(!st)),document.getElementById("resetBtn").addEventListener("click",Ce),document.getElementById("stepBtn").addEventListener("click",()=>{st&&(St=!0)}),document.getElementById("dumpBtn").addEventListener("click",un)}(async()=>{try{const e=await fetch(`${Ie}wasm/cable_solver.wasm`);if(!e.ok)throw new Error(`cable_solver.wasm: ${e.status}`);re=new ve(await WebAssembly.compile(await e.arrayBuffer())),le=Be,{world:k,game:P}=de(),pn(),hn(),window.flipperDebug={get world(){return k},get game(){return P},get dt(){return j},get flags(){return z},step(t){for(let n=0;n<t;n++)ge()},reset:Ce},requestAnimationFrame(Pe)}catch(e){throw ae.textContent=`Failed to start: ${e.message}`,e}})();
