% Simscape(TM) Multibody(TM) version: 26.1%%%%% Do not add code to this file. Do not edit the physical units shown in comments.

%%%VariableName:smiData

%============= RigidTransform%
%Initialize the RigidTransform structure array by filling in null values.
smiData.RigidTransform(9).translation = [0.0 0.0 0.0];
smiData.RigidTransform(9).angle = 0.0;
smiData.RigidTransform(9).axis = [0.0 0.0 0.0];
smiData.RigidTransform(9).ID = "";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(1).translation = [5.9050000000000002 1.7490629921259837 1.3877952755905514];  % in
smiData.RigidTransform(1).angle = 2.0943951023931957;  % rad
smiData.RigidTransform(1).axis = [0.57735026918962584 -0.57735026918962573 0.57735026918962573];
smiData.RigidTransform(1).ID = "B[Solid Base-1:-:Solid Link 1-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(2).translation = [0.49146845093017166 0.98370014179376064 0.96591375931928747];  % in
smiData.RigidTransform(2).angle = 3.1415926535897931;  % rad
smiData.RigidTransform(2).axis = [-1 -3.8976802717006869e-35 2.7719936522975064e-17];
smiData.RigidTransform(2).ID = "F[Solid Base-1:-:Solid Link 1-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(3).translation = [0.49146845093017899 1.3183458110851076 3.2395358065633815];  % in
smiData.RigidTransform(3).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(3).axis = [-0.57735026918962584 -0.57735026918962584 -0.57735026918962584];
smiData.RigidTransform(3).ID = "B[Solid Link 1-1:-:Solid Link 2-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(4).translation = [0.30840687366481068 1.8947986232524632 -0.44513322089804952];  % in
smiData.RigidTransform(4).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(4).axis = [0.57735026918962584 -0.57735026918962618 0.5773502691896254];
smiData.RigidTransform(4).ID = "F[Solid Link 1-1:-:Solid Link 2-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(5).translation = [1.2532887634285923 1.8935387807327342 4.5942368578421071];  % in
smiData.RigidTransform(5).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(5).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(5).ID = "B[Solid Link 2-1:-:Solid Link 3-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(6).translation = [0.28098456148885997 1.2374699468867276 0.047515570016100628];  % in
smiData.RigidTransform(6).angle = 2.0943951023931948;  % rad
smiData.RigidTransform(6).axis = [0.57735026918962551 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(6).ID = "F[Solid Link 2-1:-:Solid Link 3-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(7).translation = [0.3221828000849985 1.236210104367004 4.9292314948556815];  % in
smiData.RigidTransform(7).angle = 2.0943951023931953;  % rad
smiData.RigidTransform(7).axis = [0.57735026918962584 -0.57735026918962584 0.57735026918962584];
smiData.RigidTransform(7).ID = "B[Solid Link 3-1:-:Solid Gripper-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(8).translation = [5.0000000000000053 0.33338582677166073 8.287401574803166];  % in
smiData.RigidTransform(8).angle = 2.0943951023931966;  % rad
smiData.RigidTransform(8).axis = [-0.57735026918962606 -0.57735026918962573 -0.5773502691896254];
smiData.RigidTransform(8).ID = "F[Solid Link 3-1:-:Solid Gripper-1]";

%%Rotation Method - Arbitrary Axis
smiData.RigidTransform(9).translation = [-3.7229048095236563 1.3206325256203866 1.4337419888666898];  % in
smiData.RigidTransform(9).angle = 0;  % rad
smiData.RigidTransform(9).axis = [0 0 0];
smiData.RigidTransform(9).ID = "RootGround[Solid Base-1]";

%============= Solid%
%%%Product of Inertia (PoI)
%Initialize the Solid structure array by filling in null values.
smiData.Solid(5).mass = 0.0;
smiData.Solid(5).CoM = [0.0 0.0 0.0];
smiData.Solid(5).MoI = [0.0 0.0 0.0];
smiData.Solid(5).PoI = [0.0 0.0 0.0];
smiData.Solid(5).color = [0.0 0.0 0.0];
smiData.Solid(5).opacity = 0.0;
smiData.Solid(5).ID = "";

%%Visual Properties - Simple
smiData.Solid(1).mass = 0.10834852025711615;  % kg
smiData.Solid(1).CoM = [0.35345701267885693 2.2001304170029199 3.164535983064463];  % in
smiData.Solid(1).MoI = [0.31337738922094177 0.30835385966898293 0.066202448818217116];  % kg*in^2
smiData.Solid(1).PoI = [-0.0062795966783557493 -0.032387476046586067 -0.0026019005609331388];  % kg*in^2
smiData.Solid(1).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(1).opacity = 1;
smiData.Solid(1).ID = "Solid Link 2*:*Default";

%%Visual Properties - Simple
smiData.Solid(2).mass = 0.08939316284779418;  % kg
smiData.Solid(2).CoM = [0.20916572407000653 1.5483784225061994 3.1847771929413313];  % in
smiData.Solid(2).MoI = [0.21544912319286522 0.19753468083916106 0.039580559748689806];  % kg*in^2
smiData.Solid(2).PoI = [-0.0054829179592966399 -0.0092007856126222788 -0.0012687471134240544];  % kg*in^2
smiData.Solid(2).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(2).opacity = 1;
smiData.Solid(2).ID = "Solid Link 3*:*Default";

%%Visual Properties - Simple
smiData.Solid(3).mass = 1.227337078829619;  % kg
smiData.Solid(3).CoM = [6.0445364577908256 0.52903603526461507 7.6852703766231159];  % in
smiData.Solid(3).MoI = [35.494767935335865 42.744834970703813 9.9682402699774837];  % kg*in^2
smiData.Solid(3).PoI = [-1.4867180600382386 1.0560317464394362 -0.018523104333530244];  % kg*in^2
smiData.Solid(3).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(3).opacity = 1;
smiData.Solid(3).ID = "Solid Base*:*Default";

%%Visual Properties - Simple
smiData.Solid(4).mass = 0.074910387161731581;  % kg
smiData.Solid(4).CoM = [0.49146848482187261 0.96720388261700496 2.185790329422574];  % in
smiData.Solid(4).MoI = [0.063991189269639259 0.063186873427242829 0.029548868668931999];  % kg*in^2
smiData.Solid(4).PoI = [0.00081122797632078071 7.9003891900850372e-09 5.5855526173358073e-09];  % kg*in^2
smiData.Solid(4).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(4).opacity = 1;
smiData.Solid(4).ID = "Solid Link 1*:*Default";

%%Visual Properties - Simple
smiData.Solid(5).mass = 0.14430701732656928;  % kg
smiData.Solid(5).CoM = [7.6330946044991057 -8.738975331412076e-08 8.4729983761837993];  % in
smiData.Solid(5).MoI = [0.19027454719953293 0.20445271180194974 0.28754993975508453];  % kg*in^2
smiData.Solid(5).PoI = [-6.2813069089207211e-05 0.022248023516074637 0.00019256642728557303];  % kg*in^2
smiData.Solid(5).color = [0.792156862745098 0.81960784313725488 0.93333333333333335];
smiData.Solid(5).opacity = 0.25;
smiData.Solid(5).ID = "Solid Gripper*:*Default";

%============= Joint%
%%%%%%%%%%Position Target (Pos)
%Initialize the RevoluteJoint structure array by filling in null values.
smiData.RevoluteJoint(4).Rz.Pos = 0.0;
smiData.RevoluteJoint(4).ID = "";

smiData.RevoluteJoint(1).Rz.Pos = 174.19232496514115;  % deg
smiData.RevoluteJoint(1).ID = "[Solid Base-1:-:Solid Link 1-1]";

smiData.RevoluteJoint(2).Rz.Pos = -12.097068383780771;  % deg
smiData.RevoluteJoint(2).ID = "[Solid Link 1-1:-:Solid Link 2-1]";

smiData.RevoluteJoint(3).Rz.Pos = -116.6960068544663;  % deg
smiData.RevoluteJoint(3).ID = "[Solid Link 2-1:-:Solid Link 3-1]";

smiData.RevoluteJoint(4).Rz.Pos = -40.244033455814524;  % deg
smiData.RevoluteJoint(4).ID = "[Solid Link 3-1:-:Solid Gripper-1]";

