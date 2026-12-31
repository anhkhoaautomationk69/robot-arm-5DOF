function r5_vision(root,python,out,check)
cfg=jsondecode(fileread(fullfile(root,'Vision','station.json')));
xy=[180 -115;155 -25];cost=-ones(2,1);why=strings(2,1);
r=cfg.object_radius;
for i=1:2
 other=xy(3-i,:);
 box=[other-r 0 other+r cfg.object_top];
 P=r5_plan([xy(i,:) cfg.pick_z],reshape(cfg.bins.RED,1,3),cfg.grip.RED,[cfg.boxes;box]);
 why(i)=P.why;
 if isfinite(P.cost),cost(i)=P.cost;end
end
writetable(table(xy,cost,why),fullfile(out,'candidates.csv'));
writelines(jsonencode([xy cost]),fullfile(out,'costs.json'));
cmd=sprintf('"%s" -B "%s" "%s"',python,fullfile(root,'Vision','offline.py'),out);
[rc,msg]=system(cmd);disp(msg);writelines(string(msg),fullfile(out,'python.log'));
assert(rc==0,'Offline Vision failed. See python.log');
S=jsondecode(fileread(fullfile(out,'vision.json')));

check("Focal_error_px",max(abs(S.camera(1:2)-900)),25);
check("Held_out_mm",max(S.errors(17:19,2)),3);

check("Color_misses",16-trace(S.color(:,1:4)),0);
check("Shape_misses",16-trace(S.shape(:,1:4)),0);
a=S.noise;ok=a(:,2)>=0;bad=a(:,3)>0;
rmsXY=sqrt(mean(a(ok,1:2).^2,1));
disp(table(rmsXY(1),rmsXY(2),'VariableNames',{'RawRMSE_mm','MedianRMSE_mm'}));
check("Noise_RMSE_ratio",rmsXY(2)/rmsXY(1),1);
check("Outliers_accepted",nnz(ok & bad),0);

eligible=find(cost>=0);expected=0;
if ~isempty(eligible),[~,j]=min(cost(eligible));expected=eligible(j);end
check("Choice_mismatch",double(S.choice~=expected),0);
check("Missing_feasible_candidates",2-numel(eligible),0);
check("Cycle_mismatches",nnz(S.cases~=[1 1;2 1;1 -1;2 -2]),0);
end
