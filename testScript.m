%% test script
% Runs every .m script in scripts/ in "TEST MODE" (test = true), so each
% script's if(test) branch is exercised rather than its standalone/catch
% branch. The scripts/ directory is scanned dynamically (dir(*.m)), so
% newly added scripts are picked up automatically with no changes needed
% here. A failure in one script is caught and logged, not fatal, so the
% sweep always runs every script and reports a full pass/fail summary at
% the end.

clc
clear
close all
warning off

%%

disp("************ Start test script to check repo ************")

rmpath(genpath("data"))
rmpath(genpath("dependencies"))

addpath("scripts")

currentPath = pwd;
filesMatlab = dir(fullfile(currentPath+"/scripts", '*.m'));

test = true;

numFiles = size(filesMatlab,1);
scriptPassed = false(numFiles,1);
scriptError  = strings(numFiles,1);

for indexFile = 1:numFiles
    disp("************ running script "+num2str(indexFile)+"/"+num2str(numFiles)+" ************")
    scriptName = filesMatlab(indexFile).name;
    try
        run(scriptName)
        scriptPassed(indexFile) = true;
    catch runException
        scriptPassed(indexFile) = false;
        scriptError(indexFile) = string(runException.message);
        disp("!!!!!!!!!!!! SCRIPT FAILED: " + scriptName + " !!!!!!!!!!!!")
        disp(runException.message)
    end
    close all
    rmpath(genpath("data"))
    rmpath(genpath("dependencies"))
    disp("************ complete running script "+num2str(indexFile)+"/"+num2str(numFiles)+" ************")
end

%% Summary report

disp("")
disp("************ Test Summary ************")
for indexFile = 1:numFiles
    if scriptPassed(indexFile)
        disp("PASS: " + filesMatlab(indexFile).name)
    else
        disp("FAIL: " + filesMatlab(indexFile).name + " -- " + scriptError(indexFile))
    end
end

if all(scriptPassed)
    disp("************ Test Passed! ("+num2str(numFiles)+"/"+num2str(numFiles)+" scripts) ************")
else
    disp("************ Test FAILED: "+num2str(sum(~scriptPassed))+"/"+num2str(numFiles)+" scripts errored ************")
end
