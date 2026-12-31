function P=r5_plan(src,dst,grip,boxes)
% Port of makeStep/checkSeg, F=1, default servo calibration, zero roll.
P=struct('cost',Inf,'why',"IK",'step',0,'Q',[],'xyz',[],'ref',[],'stage',[]);
P.dt=.02; P.v=[65 45 50 75 65]; P.a=[130 90 100 150 130];
P.floor=[.50 .45 .40 .45 .55 .45 .40 .45 .50];
P.duration=zeros(1,9);
up=src+[0 0 50]; over=dst+[0 0 50];
X=[nan(1,3);up;src;src;up;over;dst;dst;over;nan(1,3)];
G=[0 0 0 grip grip grip grip 0 0 0];
last=zeros(1,5);
for k=1:9
    P.step=k;
    lineMove=~ismember(k,[1 5 9]);
    goal=zeros(1,5);
    if ~lineMove && k~=9
        [q,ok]=robot_arm_ik(X(k+1,:),0,G(k+1));
        if ~ok, return; end
        goal=[q G(k+1)];
    end
    N=48;
    for pass=1:2
        tau=(0:N)'/N;
        u=tau.^3.*(10-15*tau+6*tau.^2);
        ref=nan(N+1,3);
        if lineMove
            ref=X(k,:)+u.*(X(k+1,:)-X(k,:));
            Q=zeros(N+1,5);
            for j=1:N+1
                g=G(k)+u(j)*(G(k+1)-G(k));
                [q,ok]=robot_arm_ik(ref(j,:),0,g);
                if ~ok,return;end
                Q(j,:)=[q g];
            end
        else
            Q=last+u.*(goal-last);
            if k==5
                h=min(u,1-u);x=max(0,2*h-.5);
                bump=2*h-2*x.^4.*(2.5-3*x+x.^2);
                lift=max(0,min([6 60-max(last(3),goal(3)) .5*max(abs(goal(1:4)-last(1:4)))]));
                Q(:,3)=Q(:,3)+lift*bump;
            end
        end
        xyz=zeros(N+1,3);
        for j=1:N+1
            q=Q(j,:);
            if ~robot_arm_q_ok(q(1:4),q(5)),P.why="limits";return;end
            pwm=1500+[-1 -1 -1 -1 1].*q*(2000/180);
            if any(pwm<499.99 | pwm>2500.01),P.why="PWM";return;end
            T=robot_arm_fk_fast(q(1:4),q(5));xyz(j,:)=T(1:3,4)';
            if r5_hit(q,xyz(j,:),boxes),P.why="collision";return;end
        end
        [ticks,scale,rho,P.jmax]=r5_timing(Q,P.floor(k),lineMove || k==5,P.dt);
        if ~isfinite(ticks),P.why="singularity or duration";return;end
        if pass==1
            N=ticks;P.duration(k)=N*P.dt;P.speedScale(k)=scale;
        else
            P.minRho(k)=rho;
        end
    end
    keep=(1+(k>1)):size(Q,1);
    P.Q=[P.Q;Q(keep,:)];P.xyz=[P.xyz;xyz(keep,:)];
    P.ref=[P.ref;ref(keep,:)];P.stage=[P.stage;k*ones(numel(keep),1)];
    last=Q(end,:);
end
V=diff(P.Q)/P.dt;A=diff(V)/P.dt;
P.ratios=[max(abs(V)./P.v,[],'all') max(abs(A)./P.a,[],'all') max(abs(diff(A)/P.dt)./P.jmax,[],'all')];
if any(P.ratios>1.0001),P.why="motion limits";return;end
P.cost=sum(P.duration);P.why="OK";P.t=(0:size(P.Q,1)-1)'*P.dt;
P.pwm=1500+P.Q.*[-1 -1 -1 -1 1]*(2000/180);
end
