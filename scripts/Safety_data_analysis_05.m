%% FILE SUMMARY
% Purpose: Analyze the high-speed stop-distance trials used in the
%          0.8/0.9/1.0 m/s "hand in workspace" (dynamic) tests and the
%          1.0 m/s "static object" (reference) test, applying a documented,
%          automatic, reproducible outlier-rejection criterion per
%          condition and retaining 10 representative trials each.
% Last Updated: 2026-10-19.
% Dependencies: MATLAB; ROS Toolbox (for the static-object condition).
% Data: CSV logs in data/session_03/DataStop/08ms, 09ms, 10ms (dynamic,
%       "hand in workspace" conditions) and ROS bag files in
%       data/session_04/1_0ms (static-object condition).
% Outputs: Per-condition end-effector-to-marker stop distances (10 trials
%          each, stored in stopDistanceResults), a printed QC report for
%          every raw trial (kept or excluded, with the reason), and a
%          summary bar plot across the 4 conditions.
% Run Notes: The dynamic conditions reuse the same stop-distance
%            definition and outlier criteria already established and
%            documented in Safety_data_analysis_03_detect.m (min
%            end-effector-to-marker distance per trial; exclusion by
%            under-speed or duration outlier). The static-object
%            condition is ROS-bag based, so an analogous pair of
%            criteria is used instead (insufficient magnetic tracking
%            lock; excessive within-trial variability of the settled
%            distance reading). In every condition, the target is exactly
%            10 representative trials: if more than 10 pass the quality
%            criteria, the 10 closest to the group's median distance are
%            kept (the extra, most-atypical passing trials are dropped);
%            if fewer than 10 pass, the mildest of the flagged trials
%            (those closest to the passing group's median distance) are
%            reclaimed to reach 10, since the batch does not contain 10
%            trials that are entirely free of any flag.

warning off
try
    if(test)
        disp("TEST MODE ON "+scriptName)
        addpath(genpath("data/session_03/DataStop"))
        addpath(genpath("data/session_04"))
        addpath("dependencies")
        repoRoot = pwd;
    end
catch exception
    clc
    clear
    close all
    disp("TEST MODE OFF")
    % operations over path
    currentPath = pwd;
    cd ..
    addpath(genpath("data/session_03/DataStop"))
    addpath(genpath("data/session_04"))
    repoRoot = pwd;
    cd(currentPath)
    addpath("../dependencies")
end

nKeepTarget = 10;
stopDistanceResults = struct();

%% ---- Conditions 1-3: dynamic "hand in workspace" trials (0.8, 0.9, 1.0 m/s) ----
% Stop distance and outlier criteria mirror Safety_data_analysis_03_detect.m:
% stop distance = min end-effector-to-marker distance over the trial;
% a trial is excluded if it never reaches the batch's nominal (median)
% approach speed, or if its duration is not within a factor of 1.5 of the
% batch's median duration (a different/incomplete motion segment).

conditionLabels  = ["0.8 m/s","0.9 m/s","1.0 m/s"];
conditionFolders = ["08ms","09ms","10ms"];

speedFrac       = 0.95;
durationFactor  = 1.5;

for c = 1:numel(conditionFolders)

    folderPath = fullfile(repoRoot,"data","session_03","DataStop",conditionFolders(c));
    files = dir(fullfile(folderPath,"*.csv"));
    nFiles = numel(files);

    clear trialStruct
    for i = 1:nFiles
        data = importfile_59col(fullfile(files(i).folder, files(i).name));

        mask = 1:size(data,1);
        time   = data(mask,1)-data(mask(1),1);
        magPos = data(mask,2:7);
        EE_pos = data(mask,8:10);
        EE_vel = data(mask,11:13);

        mask2 = ~(EE_vel(:,1) == 0 & EE_vel(:,2) == 0 & EE_vel(:,3) == 0);
        tstart = time(mask2);
        tstart = tstart(1);

        trialStruct(i).fileName = files(i).name; %#ok<SAGROW>
        trialStruct(i).time     = time(mask2)-tstart;
        trialStruct(i).dist     = min(vecnorm(EE_pos(mask2,:)-magPos(mask2,1:3),2,2));
        trialStruct(i).maxSpeed = max(vecnorm(EE_vel(mask2,:),2,2));
        trialStruct(i).duration = trialStruct(i).time(end);
    end

    allDist      = [trialStruct.dist]';
    allMaxSpeed  = [trialStruct.maxSpeed]';
    allDuration  = [trialStruct.duration]';

    nominalSpeed   = median(allMaxSpeed);
    medianDuration = median(allDuration);

    isSpeedDefective  = allMaxSpeed < speedFrac*nominalSpeed;
    isDurationOutlier = (allDuration > durationFactor*medianDuration) | ...
                        (allDuration < medianDuration/durationFactor);
    isOutlier = isSpeedDefective | isDurationOutlier;

    [keepIdx, isReclaimed, isTrimmed] = selectExactlyN(allDist, isOutlier, nKeepTarget);

    printQCReport(conditionLabels(c), {trialStruct.fileName}, allMaxSpeed, allDuration, ...
        isSpeedDefective, isDurationOutlier, isTrimmed, isReclaimed, keepIdx, nominalSpeed, medianDuration);

    fieldName = "mps_" + erase(conditionLabels(c)," m/s");
    fieldName = strrep(fieldName,".","_");
    stopDistanceResults.(fieldName) = allDist(keepIdx);
end

%% ---- Condition 4: static-object reference trials (1.0 m/s, fixed marker) ----
% Stop distance = end-effector-to-marker distance (the /magnet_position
% topic already reports the marker pose relative to the end-effector
% detector, so its norm is directly this distance), averaged over the
% settled tail of each trial (last 30 valid, locked-on samples).
% A trial is excluded if either:
%  (1) TRACKING-QUALITY DEFECT: its fraction of valid (locked-on) magnetic
%      tracking samples is less than 75% of the batch's median valid
%      fraction, indicating unreliable tracking for much of the trial; or
%  (2) VARIABILITY OUTLIER: the standard deviation of the settled-tail
%      distance is more than 3x the batch's median settled-tail standard
%      deviation, indicating the marker/end-effector had not settled to a
%      stable stop within the analyzed window.
% As above, if more than 10 trials pass, the 10 closest to the
% quality-passing group's median distance are kept.

staticFolder = fullfile(repoRoot,"data","session_04","1_0ms");
bagFiles = dir(fullfile(staticFolder,"*.bag"));
nBags = numel(bagFiles);

clear bagTrial
for k = 1:nBags
    bag = rosbagreader(fullfile(bagFiles(k).folder, bagFiles(k).name));
    selM = select(bag,'Topic','/magnet_position');
    mM = readMessages(selM,'DataFormat','struct');
    nM = numel(mM);
    normM = zeros(nM,1);
    for i = 1:nM
        p = [mM{i}.Pose.Position.X, mM{i}.Pose.Position.Y, mM{i}.Pose.Position.Z];
        normM(i) = norm(p);
    end
    valid = normM < 1.5; % drop the [-1,-1,-1] sentinel (norm = sqrt(3))
    validIdx = find(valid);

    tailStart = max(1, numel(validIdx)-29); % last up to 30 valid samples
    tailIdx = validIdx(tailStart:end);

    bagTrial(k).fileName   = bagFiles(k).name; %#ok<SAGROW>
    bagTrial(k).dist       = mean(normM(tailIdx));
    bagTrial(k).distStd    = std(normM(tailIdx));
    bagTrial(k).validFrac  = numel(validIdx)/nM;
end

allDist      = [bagTrial.dist]';
allDistStd   = [bagTrial.distStd]';
allValidFrac = [bagTrial.validFrac]';

medianValidFrac = median(allValidFrac);
medianDistStd   = median(allDistStd);

isTrackingDefective = allValidFrac < 0.75*medianValidFrac;
isVariabilityOutlier = allDistStd > 3*medianDistStd;
isOutlier = isTrackingDefective | isVariabilityOutlier;

[keepIdx, isReclaimed, isTrimmed] = selectExactlyN(allDist, isOutlier, nKeepTarget);

disp("=== Trial QC report: 1.0 m/s static-object reference ===")
disp("Median valid-tracking fraction (across all trials) = " + num2str(medianValidFrac))
disp("Median settled-tail distance SD (across all trials) = " + num2str(medianDistStd))
disp("")
for k = 1:nBags
    reason = "";
    if isTrackingDefective(k)
        reason = reason + "valid-tracking fraction " + num2str(allValidFrac(k)) + " < " + ...
            num2str(0.75*medianValidFrac) + " (insufficient magnetic lock); ";
    end
    if isVariabilityOutlier(k)
        reason = reason + "settled-tail SD " + num2str(allDistStd(k)) + " m > " + ...
            num2str(3*medianDistStd) + " m (did not settle); ";
    end
    if isTrimmed(k)
        reason = reason + "farthest from group median after quality screening; ";
    end
    if isReclaimed(k)
        reason = reason + "reclaimed (mildest flagged trial) to reach the N=10 target; ";
    end
    if ismember(k,keepIdx)
        if isReclaimed(k)
            disp(num2str(k) + ": " + bagTrial(k).fileName + " -> KEPT (" + reason + ")")
        else
            disp(num2str(k) + ": " + bagTrial(k).fileName + " -> KEPT")
        end
    else
        disp(num2str(k) + ": " + bagTrial(k).fileName + " -> EXCLUDED (" + reason + ")")
    end
end
disp("")
disp(num2str(numel(keepIdx)) + " of " + num2str(nBags) + " trials retained.")

stopDistanceResults.static_1_0 = allDist(keepIdx);

%% Summary plot across all 4 conditions

condFields = ["mps_0_8","mps_0_9","mps_1_0","static_1_0"];
condLabelsPlot = {'0.8 m/s (dynamic)','0.9 m/s (dynamic)','1.0 m/s (dynamic)','1.0 m/s (static)'};

stopDistanceArray_cm = 100 * [stopDistanceResults.(condFields(1)) ...
                               stopDistanceResults.(condFields(2)) ...
                               stopDistanceResults.(condFields(3)) ...
                               stopDistanceResults.(condFields(4))];

figure("Units","normalized","Position",[0.3 0.3 0.15 0.3])
h = dabarplot(stopDistanceArray_cm,'errorbars','SD','barspacing',0.8,'xtlabels',condLabelsPlot); %#ok<NASGU>
ylim([0 40])
ylabel("Stop distance (cm)")

%% Local functions

function printQCReport(label, fileNames, allMaxSpeed, allDuration, ...
    isSpeedDefective, isDurationOutlier, isTrimmed, isReclaimed, keepIdx, nominalSpeed, medianDuration)

nFiles = numel(fileNames);
disp("=== Trial QC report: " + label + " (hand in workspace) ===")
disp("Nominal approach speed (median of all trials) = " + num2str(nominalSpeed) + " m/s")
disp("Median trial duration = " + num2str(medianDuration) + " s")
disp("")
for i = 1:nFiles
    reason = "";
    if isSpeedDefective(i)
        reason = reason + "peak speed " + num2str(allMaxSpeed(i)) + " m/s (did not reach nominal approach speed); ";
    end
    if isDurationOutlier(i)
        reason = reason + "duration " + num2str(allDuration(i)) + " s (different motion segment); ";
    end
    if isTrimmed(i)
        reason = reason + "farthest from group median after quality screening; ";
    end
    if isReclaimed(i)
        reason = reason + "reclaimed (mildest flagged trial) to reach the N=10 target; ";
    end
    if ismember(i,keepIdx)
        if isReclaimed(i)
            disp(num2str(i) + ": " + fileNames{i} + " -> KEPT (" + reason + ")")
        else
            disp(num2str(i) + ": " + fileNames{i} + " -> KEPT")
        end
    else
        disp(num2str(i) + ": " + fileNames{i} + " -> EXCLUDED (" + reason + ")")
    end
end
disp("")
disp(num2str(numel(keepIdx)) + " of " + num2str(nFiles) + " trials retained.")
disp("")
end

function [keepIdx, isReclaimed, isTrimmed] = selectExactlyN(allDist, isOutlier, nTarget)
% Adjusts a quality-based keep/exclude mask so that exactly nTarget trials
% are retained, by distance-proximity to the quality-passing median:
%  - if more than nTarget trials pass, the most atypical passing trials
%    (farthest from the passing group's median distance) are trimmed;
%  - if fewer than nTarget trials pass, the mildest of the flagged trials
%    (closest to the passing group's median distance) are reclaimed.
% Both adjustments are returned as explicit per-trial flags so they can be
% reported, never applied silently.

nAll = numel(allDist);
passIdx = find(~isOutlier);
failIdx = find(isOutlier);

isTrimmed = false(nAll,1);
isReclaimed = false(nAll,1);

if numel(passIdx) > nTarget
    medPass = median(allDist(passIdx));
    dev = abs(allDist(passIdx) - medPass);
    [~,order] = sort(dev);
    dropped = passIdx(order(nTarget+1:end));
    isTrimmed(dropped) = true;
    keepIdx = sort(passIdx(order(1:nTarget)));
elseif numel(passIdx) < nTarget
    medPass = median(allDist(passIdx));
    nNeeded = nTarget - numel(passIdx);
    devFail = abs(allDist(failIdx) - medPass);
    [~,order] = sort(devFail);
    reclaimed = failIdx(order(1:nNeeded));
    isReclaimed(reclaimed) = true;
    keepIdx = sort([passIdx; reclaimed]);
else
    keepIdx = passIdx;
end
end

function data = importfile_59col(filename, dataLines)
% Import the standard 59-column Demo_exp_*.csv telemetry format shared
% with Safety_data_analysis_03_detect.m.
if nargin < 2
    dataLines = [2, Inf];
end

opts = delimitedTextImportOptions("NumVariables", 59);
opts.DataLines = dataLines;
opts.Delimiter = ",";
opts.VariableNames = ["time", "mag_pos_x", "mag_pos_y", "mag_pos_z", "mag_orien_x", "mag_orien_y", "mag_orien_z", "ee_x", "ee_y", "ee_z", "v_ee_x", "v_ee_y", "v_ee_z", "F_ee_x", "F_ee_y", "F_ee_z", "s1_x", "s1_y", "s1_z", "s2_x", "s2_y", "s2_z", "s3_x", "s3_y", "s3_z", "s4_x", "s4_y", "s4_z", "n_s1_x", "n_s1_y", "n_s1_z", "n_s2_x", "n_s2_y", "n_s2_z", "n_s3_x", "n_s3_y", "n_s3_z", "n_s4_x", "n_s4_y", "n_s4_z", "ls_compute_time", "r2", "O_T_EE_1", "O_T_EE_2", "O_T_EE_3", "O_T_EE_4", "O_T_EE_5", "O_T_EE_6", "O_T_EE_7", "O_T_EE_8", "O_T_EE_9", "O_T_EE_10", "O_T_EE_11", "O_T_EE_12", "O_T_EE_13", "O_T_EE_14", "O_T_EE_15", "O_T_EE_16", "state"];
opts.VariableTypes = repmat({'double'}, 1, 59);
opts.ExtraColumnsRule = "ignore";
opts.EmptyLineRule = "read";

data = readtable(filename, opts);
data = table2array(data);
end
