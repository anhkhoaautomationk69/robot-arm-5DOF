function r5_plots(t,Q,out)
% Numerical checks on commanded positions. No measured feedback.
n=numel(t); E=nan(n,3);
for i=1:n
    q=Q(i,1:4);g=Q(i,5);
    T=robot_arm_dh(q,g);F=robot_arm_fk_fast(q,g);
    E(i,1)=norm(T(1:3,4)-F(1:3,4));
    [b,ok]=robot_arm_ik(T(1:3,4),q(4),g);
    if ok
        B=robot_arm_fk_fast(b,g);E(i,2)=norm(B(1:3,4)-T(1:3,4));
    end
    J=robot_arm_jacobian(q,g);s=svd(J(1:3,1:3));
    E(i,3)=1/(norm(s)*norm(1./s));
end
f=findobj(groot,'Type','figure','Tag','Robot5Motion');
if isempty(f)
    f=figure('Tag','Robot5Motion','Name','Robot 5 | Command reference','NumberTitle','off','Color','w','Position',[65 60 1150 680]);
else
    f=f(1);clf(f);figure(f);
end
tiledlayout(f,2,2,'Padding','compact','TileSpacing','compact');
nexttile;plot(t,E(:,1));grid on;title('FK | DH vs closed form');ylabel('Error (mm)');xlabel('s');
nexttile;plot(t,E(:,2));grid on;title(sprintf('IK | FK round trip (%d failed)',nnz(isnan(E(:,2)))));ylabel('Error (mm)');xlabel('s');
nexttile;plot(t,E(:,3));yline(.01,'r--');yline(.06,'k:');grid on;title('Jacobian | J1-J3');ylabel('Reciprocal Frobenius condition');xlabel('s');
nexttile;plot(t,Q,'LineWidth',1.2);grid on;title('Interpolation | joint commands');ylabel('deg');xlabel('s');legend('J1','J2','J3','J4','J5');
if nargin>2,exportgraphics(f,fullfile(out,'Robot5_motion.png'),'Resolution',200);end
end
