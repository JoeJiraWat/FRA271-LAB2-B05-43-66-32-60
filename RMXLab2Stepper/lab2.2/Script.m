%% FRA271 Lab 2.2: Stepper Motor Automated Experiment (3 Full Runs x 1 Trial per Run)
% คุณสมบัติ:
% 1. รันทดสอบซ้ำทั้ง 3 การทดลอง (Exp 1, Exp 2, Exp 3) ครบชุด จำนวน 3 รอบใหญ่ (Run_1, Run_2, Run_3)
% 2. ภายในแต่ละ Run เก็บเงื่อนไขละ 1 ครั้ง (รวม 3 รอบใหญ่ = 3 ข้อมูลซ้ำต่อเงื่อนไข)
% 3. แยกโฟลเดอร์ของแต่ละ Run และแต่ละ Experiment ชัดเจน พร้อมโฟลเดอร์ Results_Summary แยกทุกรอบ
% 4. สร้างโฟลเดอร์ Overall_Summary_All_Runs รวมค่าเฉลี่ยและ SD เปรียบเทียบทั้ง 3 รอบให้อัตโนมัติ
% 5. เช็คไฟล์เดิมก่อนรัน (หากมีแล้วจะข้ามทันที กด Run ซ้ำกี่รอบก็ได้ไม่ทับของเดิม)

clear; clc; close all;

%% ==================== 1. ตั้งค่าพื้นฐาน (แก้ไขตรงนี้ก่อนรัน) ====================
COM_PORT        = 'COM24';  % <-- ตรวจสอบ COM Port ใน Device Manager (เช่น 'COM4', 'COM9', 'COM24')
SOURCE_SLX      = 'C:\Users\rosva\FRA271_LAB2_ACTUATOR_FRAB12\DC Motor and Stepper\MotorXploer.slx'; % ชื่อไฟล์ Simulink ต้นฉบับ
BASE_SAVE_DIR   = 'D:\RMX_Lab2\lab2.2\'; % โฟลเดอร์หลักใน Drive D

NUM_MAIN_RUNS   = 3;        % จำนวนรอบการทดสอบใหญ่ (Run_1, Run_2, Run_3)
STEP_ANGLE_DEG  = 1.8;      % มุม Step พื้นฐานของมอเตอร์ (1.8 deg = 200 steps/rev)
DIR_VAL         = 0;        % ทิศทางการหมุน (0 หรือ 1)

%% ==================== 2. เตรียมโฟลเดอร์หลักและตรวจสอบไฟล์ Simulink ====================
if ~exist(BASE_SAVE_DIR, 'dir')
    mkdir(BASE_SAVE_DIR);
end

expFolders = {'Exp1_Freq_vs_Speed', 'Exp2_Loss_Step', 'Exp3_Acceleration', 'Results_Summary'};
for r = 1:NUM_MAIN_RUNS
    runDir = fullfile(BASE_SAVE_DIR, sprintf('Run_%d', r));
    if ~exist(runDir, 'dir')
        mkdir(runDir);
    end
    for k = 1:numel(expFolders)
        subPath = fullfile(runDir, expFolders{k});
        if ~exist(subPath, 'dir')
            mkdir(subPath);
        end
    end
end

OVERALL_DIR = fullfile(BASE_SAVE_DIR, 'Overall_Summary_All_Runs');
if ~exist(OVERALL_DIR, 'dir')
    mkdir(OVERALL_DIR);
end

% สร้างไฟล์โมเดลสำเนาสำหรับรันอัตโนมัติ (ไม่ไปยุ่งกับไฟล์ต้นฉบับ)
workModelName = 'MotorXploer_Auto';
workModelPath = fullfile(BASE_SAVE_DIR, [workModelName '.slx']);

if bdIsLoaded(workModelName)
    close_system(workModelName, 0);
end

if ~exist(workModelPath, 'file')
    if ~exist(SOURCE_SLX, 'file')
        error('ไม่พบไฟล์ %s กรุณาย้าย Current Folder ของ MATLAB ไปที่โฟลเดอร์ที่มีไฟล์ .slx ก่อนรัน', SOURCE_SLX);
    end
    copyfile(SOURCE_SLX, workModelPath);
    fprintf('[INIT] คัดลอกโมเดลไปที่: %s\n', workModelPath);
else
    fprintf('[INIT] พบโมเดลสำเนาเดิมแล้ว ใช้ไฟล์: %s\n', workModelPath);
end

% โหลดโมเดลและตั้งค่า COM Port + Signal Logging
load_system(workModelPath);
serialBlocks = {'Host Serial Setup', 'Host Serial Rx1', 'Host Serial Tx'};
for b = 1:numel(serialBlocks)
    blkPath = [workModelName '/' serialBlocks{b}];
    if getSimulinkBlockHandle(blkPath) ~= -1
        set_param(blkPath, 'port', COM_PORT);
    end
end

rxHandle = getSimulinkBlockHandle([workModelName '/Host Serial Rx1']);
ph = get_param(rxHandle, 'PortHandles');
set_param(ph.Outport(2), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Motor_Angular_Velocity');
set_param(ph.Outport(6), 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', 'Stepper_Freq_Echo');

set_param([workModelName '/PWM Range'], 'Value', '0');
set_param([workModelName '/EN'], 'Value', '1');
set_param([workModelName '/DIR'], 'Value', num2str(DIR_VAL));
save_system(workModelPath);

%% ==================== 3. กำหนดตารางเงื่อนไขการทดลอง ====================
modes = {
    'FullStep',   0, 0, 0, 1;
    'HalfStep',   1, 0, 0, 2;
    'Micro_1_4',  0, 1, 0, 4;
    'Micro_1_8',  1, 1, 0, 8;
    'Micro_1_16', 0, 0, 1, 16;
    'Micro_1_32', 1, 0, 1, 32
};

% การทดลองที่ 1: ความถี่ vs ความเร็วรอบในแต่ละโหมด
exp1_freqs    = [100, 200, 400, 600, 800, 1000]; % Hz
exp1_duration = 5.0; % วินาที

% การทดลองที่ 2: ไล่ความถี่หาจุดเกิด Loss Step
exp2_mode_indices = [1, 2, 3]; % FullStep, HalfStep, Micro_1_4
exp2_freqs        = 200:200:2400; % Hz
exp2_duration     = 4.0; % วินาที

% การทดลองที่ 3: ผลของ Linear Acceleration ต่อจุดเกิด Loss Step
exp3_mode_idx = 1; % FullStep
exp3_accels   = [200, 500, 1000, 2000]; % Hz/s
exp3_f_start  = 100;  % Hz
exp3_f_target = 3000; % Hz

%% ==================== 4. วนลูปรันการทดลองทั้ง 3 รอบใหญ่ (Run_1 ถึง Run_3) ====================
for runIdx = 1:NUM_MAIN_RUNS
    RUN_DIR    = fullfile(BASE_SAVE_DIR, sprintf('Run_%d', runIdx));
    RESULT_DIR = fullfile(RUN_DIR, 'Results_Summary');
    
    fprintf('\n************************************************************************\n');
    fprintf('>>> เริ่มการทดสอบชุดที่ %d / %d (เก็บลงโฟลเดอร์: %s) <<<\n', runIdx, NUM_MAIN_RUNS, RUN_DIR);
    fprintf('************************************************************************\n');
    
    ensure_constant_freq_block(workModelName);
    
    % -------------------- EXP 1: Frequency vs Speed --------------------
    fprintf('\n--- [Run %d] Exp 1: Frequency vs Speed ---\n', runIdx);
    for m = 1:size(modes, 1)
        modeName = modes{m, 1};
        m0 = modes{m, 2}; m1 = modes{m, 3}; m2 = modes{m, 4}; microDiv = modes{m, 5};
        for f = exp1_freqs
            fileName = sprintf('Run%d_Exp1_%s_F%dHz.mat', runIdx, modeName, f);
            fullFilePath = fullfile(RUN_DIR, expFolders{1}, fileName);
            
            if exist(fullFilePath, 'file')
                fprintf('[SKIP] %s\n', fileName);
                continue;
            end
            
            fprintf('[RUN ] %s ... ', fileName);
            run_constant_freq_trial(workModelName, m0, m1, m2, f, exp1_duration, fullFilePath, STEP_ANGLE_DEG, microDiv);
            fprintf('OK!\n');
            pause(1.5);
        end
    end
    
    % -------------------- EXP 2: Loss Step Threshold --------------------
    fprintf('\n--- [Run %d] Exp 2: Loss Step Threshold ---\n', runIdx);
    for m = exp2_mode_indices
        modeName = modes{m, 1};
        m0 = modes{m, 2}; m1 = modes{m, 3}; m2 = modes{m, 4}; microDiv = modes{m, 5};
        for f = exp2_freqs
            fileName = sprintf('Run%d_Exp2_%s_F%dHz.mat', runIdx, modeName, f);
            fullFilePath = fullfile(RUN_DIR, expFolders{2}, fileName);
            
            if exist(fullFilePath, 'file')
                fprintf('[SKIP] %s\n', fileName);
                continue;
            end
            
            fprintf('[RUN ] %s ... ', fileName);
            run_constant_freq_trial(workModelName, m0, m1, m2, f, exp2_duration, fullFilePath, STEP_ANGLE_DEG, microDiv);
            fprintf('OK!\n');
            pause(1.5);
        end
    end
    
    % -------------------- EXP 3: Linear Acceleration --------------------
    fprintf('\n--- [Run %d] Exp 3: Linear Acceleration ---\n', runIdx);
    modeName = modes{exp3_mode_idx, 1};
    m0 = modes{exp3_mode_idx, 2}; m1 = modes{exp3_mode_idx, 3}; m2 = modes{exp3_mode_idx, 4}; microDiv = modes{exp3_mode_idx, 5};
    
    switch_to_ramp_block(workModelName);
    rampBlk = [workModelName '/Stepper_Ramp'];
    
    for acc = exp3_accels
        rampDuration = (exp3_f_target - exp3_f_start) / acc + 2.0;
        fileName = sprintf('Run%d_Exp3_%s_Accel%dHzps.mat', runIdx, modeName, acc);
        fullFilePath = fullfile(RUN_DIR, expFolders{3}, fileName);
        
        if exist(fullFilePath, 'file')
            fprintf('[SKIP] %s\n', fileName);
            continue;
        end
        
        fprintf('[RUN ] %s (%.1f s) ... ', fileName, rampDuration);
        set_param(rampBlk, 'slope', num2str(acc), 'start', '0.5', 'InitialOutput', num2str(exp3_f_start));
        run_ramp_trial(workModelName, m0, m1, m2, exp3_f_start, exp3_f_target, acc, rampDuration, fullFilePath, STEP_ANGLE_DEG, microDiv);
        fprintf('OK!\n');
        pause(2.0);
    end
    
    % คืนค่าบล็อก Stepper Frequency กลับเป็น Constant หลังจบ Exp 3 ของรอบนี้
    ensure_constant_freq_block(workModelName);
    set_param([workModelName '/EN'], 'Value', '1');
    save_system(workModelPath);
    
    % สรุปผลและ Save รูปกราฟของ Run นี้ลงใน Run_X\Results_Summary
    fprintf('--- [Run %d] กำลังบันทึกตารางสรุปและรูปกราฟลง %s ---\n', runIdx, RESULT_DIR);
    analyze_and_plot_single_run(runIdx, RUN_DIR, expFolders, RESULT_DIR, modes, exp1_freqs, exp2_mode_indices, exp2_freqs, exp3_mode_idx, exp3_accels);
end

%% ==================== 5. สรุปผลรวมเปรียบเทียบทั้ง 3 รอบใหญ่ ====================
fprintf('\n========================================================================\n');
fprintf('>>> กำลังสร้างตารางและกราฟสรุปผลรวมทั้ง %d รอบลง %s <<<\n', NUM_MAIN_RUNS, OVERALL_DIR);
fprintf('========================================================================\n');
summarize_overall_runs(BASE_SAVE_DIR, OVERALL_DIR, NUM_MAIN_RUNS, modes, exp1_freqs, exp2_mode_indices, exp3_mode_idx, exp3_accels);

fprintf('\n>>> เสร็จสิ้นการทดสอบซ้ำครบทั้ง 3 รอบเรียบร้อยแล้ว! <<<\n');

%% ==================== Helper Functions: Simulink Block Management ====================
function switch_to_ramp_block(modelName)
    constBlk = [modelName '/Stepper Frequency'];
    rampBlk  = [modelName '/Stepper_Ramp'];
    if getSimulinkBlockHandle(constBlk) ~= -1
        constPos = get_param(constBlk, 'Position');
        delete_line(modelName, 'Stepper Frequency/1', 'Data Type Conversion8/1');
        delete_block(constBlk);
        add_block('simulink/Sources/Ramp', rampBlk, 'Position', constPos);
        add_line(modelName, 'Stepper_Ramp/1', 'Data Type Conversion8/1', 'autorouting', 'on');
    end
end

function ensure_constant_freq_block(modelName)
    constBlk = [modelName '/Stepper Frequency'];
    rampBlk  = [modelName '/Stepper_Ramp'];
    if getSimulinkBlockHandle(rampBlk) ~= -1
        rampPos = get_param(rampBlk, 'Position');
        delete_line(modelName, 'Stepper_Ramp/1', 'Data Type Conversion8/1');
        delete_block(rampBlk);
        add_block('simulink/Sources/Constant', constBlk, 'Position', rampPos, 'Value', '2000', 'OutDataTypeStr', 'single');
        add_line(modelName, 'Stepper Frequency/1', 'Data Type Conversion8/1', 'autorouting', 'on');
    end
end

%% ==================== Helper Functions: Data Collection ====================
function run_constant_freq_trial(modelName, m0, m1, m2, freqHz, durationSec, savePath, stepAngle, microDiv)
    set_param([modelName '/M0'], 'Value', num2str(m0));
    set_param([modelName '/M1'], 'Value', num2str(m1));
    set_param([modelName '/M2'], 'Value', num2str(m2));
    set_param([modelName '/Stepper Frequency'], 'Value', num2str(freqHz));
    set_param([modelName '/EN'], 'Value', '0'); % Enable มอเตอร์ (Active Low)
    set_param(modelName, 'StopTime', num2str(durationSec));
    
    simOut = sim(modelName);
    
    % ปิดมอเตอร์ทันทีหลังจบรอบ
    set_param([modelName '/EN'], 'Value', '1');
    set_param([modelName '/Stepper Frequency'], 'Value', '0');
    set_param(modelName, 'StopTime', '0.2');
    sim(modelName);
    
    velTs  = simOut.logsout.getElement('Motor_Angular_Velocity').Values;
    freqTs = simOut.logsout.getElement('Stepper_Freq_Echo').Values;
    
    time_s     = velTs.Time;
    omega_meas = velTs.Data;
    freq_echo  = freqTs.Data;
    
    stepsPerRev  = (360 / stepAngle) * microDiv;
    omega_theory = (freqHz / stepsPerRev) * 2 * pi;
    steadyIdx    = time_s >= 1.5;
    omega_mean   = mean(abs(omega_meas(steadyIdx)));
    omega_sd     = std(abs(omega_meas(steadyIdx)));
    
    save(savePath, 'time_s', 'omega_meas', 'freq_echo', 'freqHz', ...
         'm0', 'm1', 'm2', 'microDiv', 'omega_theory', 'omega_mean', 'omega_sd');
end

function run_ramp_trial(modelName, m0, m1, m2, fStart, fTarget, accelRate, durationSec, savePath, stepAngle, microDiv)
    set_param([modelName '/M0'], 'Value', num2str(m0));
    set_param([modelName '/M1'], 'Value', num2str(m1));
    set_param([modelName '/M2'], 'Value', num2str(m2));
    set_param([modelName '/EN'], 'Value', '0');
    set_param(modelName, 'StopTime', num2str(durationSec));
    
    simOut = sim(modelName);
    
    set_param([modelName '/EN'], 'Value', '1');
    set_param(modelName, 'StopTime', '0.2');
    sim(modelName);
    
    velTs  = simOut.logsout.getElement('Motor_Angular_Velocity').Values;
    freqTs = simOut.logsout.getElement('Stepper_Freq_Echo').Values;
    
    time_s      = velTs.Time;
    omega_meas  = velTs.Data;
    freq_echo   = freqTs.Data;
    stepsPerRev = (360 / stepAngle) * microDiv;
    omega_theory_vec = (double(freq_echo) / stepsPerRev) * 2 * pi;
    
    save(savePath, 'time_s', 'omega_meas', 'freq_echo', 'fStart', 'fTarget', ...
         'accelRate', 'm0', 'm1', 'm2', 'microDiv', 'omega_theory_vec');
end

%% ==================== Helper Function: Single Run Analysis & Plot ====================
function analyze_and_plot_single_run(runIdx, runDir, expFolders, resultDir, modes, exp1_freqs, exp2_mode_indices, exp2_freqs, exp3_mode_idx, exp3_accels)
    colors = lines(6);
    
    % --- 1. Exp 1 ---
    exp1_rows = {};
    fig1 = figure('Visible', 'off', 'Position', [100, 100, 1000, 600], 'Color', 'w');
    hold on; grid on; box on;
    for m = 1:size(modes, 1)
        modeName = modes{m, 1};
        microDiv = modes{m, 5};
        measVec = nan(size(exp1_freqs)); sdVec = nan(size(exp1_freqs)); theoryVec = nan(size(exp1_freqs));
        for fi = 1:numel(exp1_freqs)
            f = exp1_freqs(fi);
            fPath = fullfile(runDir, expFolders{1}, sprintf('Run%d_Exp1_%s_F%dHz.mat', runIdx, modeName, f));
            if exist(fPath, 'file')
                d = load(fPath);
                measVec(fi) = d.omega_mean; sdVec(fi) = d.omega_sd; theoryVec(fi) = d.omega_theory;
                errPct = abs(d.omega_mean - d.omega_theory) / max(d.omega_theory, 1e-6) * 100;
                exp1_rows(end+1, :) = {runIdx, modeName, microDiv, f, d.omega_theory, d.omega_mean, d.omega_sd, d.omega_mean*60/(2*pi), errPct}; %#ok<AGROW>
            end
        end
        errorbar(exp1_freqs, measVec, sdVec, '-o', 'Color', colors(m,:), 'LineWidth', 1.6, 'DisplayName', sprintf('%s (Meas)', strrep(modeName, '_', ' ')));
        plot(exp1_freqs, theoryVec, '--', 'Color', colors(m,:), 'LineWidth', 1.1, 'DisplayName', sprintf('%s (Theory)', strrep(modeName, '_', ' ')));
    end
    xlabel('Stepper Pulse Frequency (Hz)', 'FontWeight', 'bold');
    ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
    title(sprintf('[Run %d] Exp 1: Stepper Frequency vs Angular Velocity', runIdx), 'FontWeight', 'bold');
    legend('Location', 'northwest', 'NumColumns', 2, 'FontSize', 8);
    saveas(fig1, fullfile(resultDir, sprintf('Run%d_Exp1_Freq_vs_Speed.fig', runIdx)));
    exportgraphics(fig1, fullfile(resultDir, sprintf('Run%d_Exp1_Freq_vs_Speed.png', runIdx)), 'Resolution', 300);
    close(fig1);
    
    T_Exp1 = cell2table(exp1_rows, 'VariableNames', {'Run', 'DriveMode', 'MicrostepDiv', 'Freq_Hz', 'Theory_rad_s', 'MeasMean_rad_s', 'MeasSD_rad_s', 'Meas_RPM', 'PercentError'});
    writetable(T_Exp1, fullfile(resultDir, sprintf('Run%d_Summary_Exp1.csv', runIdx)));

    % --- 2. Exp 2 ---
    exp2_rows = {}; loss_summary_rows = {};
    fig2 = figure('Visible', 'off', 'Position', [150, 150, 1000, 600], 'Color', 'w');
    hold on; grid on; box on;
    for idx = 1:numel(exp2_mode_indices)
        m = exp2_mode_indices(idx);
        modeName = modes{m, 1};
        measVec = nan(size(exp2_freqs)); sdVec = nan(size(exp2_freqs)); theoryVec = nan(size(exp2_freqs));
        lossFreq = NaN;
        for fi = 1:numel(exp2_freqs)
            f = exp2_freqs(fi);
            fPath = fullfile(runDir, expFolders{2}, sprintf('Run%d_Exp2_%s_F%dHz.mat', runIdx, modeName, f));
            if exist(fPath, 'file')
                d = load(fPath);
                measVec(fi) = d.omega_mean; sdVec(fi) = d.omega_sd; theoryVec(fi) = d.omega_theory;
                errPct = abs(d.omega_mean - d.omega_theory) / max(d.omega_theory, 1e-6) * 100;
                isLoss = errPct > 15.0;
                if isnan(lossFreq) && isLoss
                    lossFreq = f;
                end
                exp2_rows(end+1, :) = {runIdx, modeName, f, d.omega_theory, d.omega_mean, d.omega_sd, errPct, isLoss}; %#ok<AGROW>
            end
        end
        loss_summary_rows(end+1, :) = {runIdx, modeName, lossFreq}; %#ok<AGROW>
        
        errorbar(exp2_freqs, measVec, sdVec, '-s', 'Color', colors(idx,:), 'LineWidth', 1.6, 'DisplayName', sprintf('%s Meas (Loss ~ %.0f Hz)', strrep(modeName, '_', ' '), lossFreq));
        plot(exp2_freqs, theoryVec, '--', 'Color', colors(idx,:), 'LineWidth', 1.1, 'DisplayName', sprintf('%s Theory', strrep(modeName, '_', ' ')));
    end
    xlabel('Step Input Frequency (Hz)', 'FontWeight', 'bold');
    ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
    title(sprintf('[Run %d] Exp 2: Loss Step Analysis', runIdx), 'FontWeight', 'bold');
    legend('Location', 'northwest', 'FontSize', 9);
    saveas(fig2, fullfile(resultDir, sprintf('Run%d_Exp2_Loss_Step.fig', runIdx)));
    exportgraphics(fig2, fullfile(resultDir, sprintf('Run%d_Exp2_Loss_Step.png', runIdx)), 'Resolution', 300);
    close(fig2);
    
    T_Exp2 = cell2table(exp2_rows, 'VariableNames', {'Run', 'DriveMode', 'Freq_Hz', 'Theory_rad_s', 'MeasMean_rad_s', 'MeasSD_rad_s', 'PercentError', 'IsLossStep'});
    T_Exp2_Thresh = cell2table(loss_summary_rows, 'VariableNames', {'Run', 'DriveMode', 'LossFreq_Hz'});
    writetable(T_Exp2, fullfile(resultDir, sprintf('Run%d_Summary_Exp2_Detail.csv', runIdx)));
    writetable(T_Exp2_Thresh, fullfile(resultDir, sprintf('Run%d_Summary_Exp2_Threshold.csv', runIdx)));

    % --- 3. Exp 3 ---
    exp3_rows = {};
    modeName3 = modes{exp3_mode_idx, 1};
    nAcc = numel(exp3_accels);
    fig3 = figure('Visible', 'off', 'Position', [200, 120, 1100, 750], 'Color', 'w');
    for ai = 1:nAcc
        acc = exp3_accels(ai);
        subplot(ceil(nAcc/2), 2, ai); hold on; grid on; box on;
        maxFreq = NaN; maxSpeed = NaN;
        fPath = fullfile(runDir, expFolders{3}, sprintf('Run%d_Exp3_%s_Accel%dHzps.mat', runIdx, modeName3, acc));
        if exist(fPath, 'file')
            d = load(fPath);
            wMeas = abs(d.omega_meas); wTh = abs(d.omega_theory_vec); fEcho = double(d.freq_echo);
            activeIdx = fEcho > (d.fStart + 100);
            stallIdx  = find(activeIdx & (abs(wMeas - wTh)./max(wTh, 1e-6) > 0.20), 1, 'first');
            if ~isempty(stallIdx)
                maxFreq = fEcho(stallIdx); maxSpeed = max(wMeas(1:stallIdx));
            else
                maxFreq = max(fEcho); maxSpeed = max(wMeas);
            end
            yyaxis left; plot(d.time_s, wMeas, '-', 'LineWidth', 1.5); plot(d.time_s, wTh, '--', 'LineWidth', 1.2); ylabel('rad/s');
            yyaxis right; plot(d.time_s, fEcho, ':', 'LineWidth', 1.3); ylabel('Hz');
        end
        exp3_rows(end+1, :) = {runIdx, modeName3, acc, maxFreq, maxSpeed}; %#ok<AGROW>
        title(sprintf('Accel = %d Hz/s (Max ~ %.0f Hz)', acc, maxFreq));
        xlabel('Time (s)');
    end
    sgtitle(sprintf('[Run %d] Exp 3: Effect of Linear Acceleration (%s)', runIdx, modeName3), 'FontWeight', 'bold');
    saveas(fig3, fullfile(resultDir, sprintf('Run%d_Exp3_Acceleration.fig', runIdx)));
    exportgraphics(fig3, fullfile(resultDir, sprintf('Run%d_Exp3_Acceleration.png', runIdx)), 'Resolution', 300);
    close(fig3);
    
    T_Exp3 = cell2table(exp3_rows, 'VariableNames', {'Run', 'DriveMode', 'Accel_Hz_per_s', 'MaxFreq_Hz', 'MaxSpeed_rad_s'});
    writetable(T_Exp3, fullfile(resultDir, sprintf('Run%d_Summary_Exp3.csv', runIdx)));
    save(fullfile(resultDir, sprintf('Run%d_All_Tables.mat', runIdx)), 'T_Exp1', 'T_Exp2', 'T_Exp2_Thresh', 'T_Exp3');
end

%% ==================== Helper Function: Overall Summary Across 3 Runs ====================
function summarize_overall_runs(baseDir, overallDir, numRuns, modes, exp1_freqs, exp2_mode_indices, exp3_mode_idx, exp3_accels)
    all_T1 = table(); all_T2_Thresh = table(); all_T3 = table();
    for r = 1:numRuns
        resDir = fullfile(baseDir, sprintf('Run_%d', r), 'Results_Summary');
        f1 = fullfile(resDir, sprintf('Run%d_Summary_Exp1.csv', r));
        f2 = fullfile(resDir, sprintf('Run%d_Summary_Exp2_Threshold.csv', r));
        f3 = fullfile(resDir, sprintf('Run%d_Summary_Exp3.csv', r));
        if exist(f1, 'file'), all_T1 = [all_T1; readtable(f1)]; end %#ok<AGROW>
        if exist(f2, 'file'), all_T2_Thresh = [all_T2_Thresh; readtable(f2)]; end %#ok<AGROW>
        if exist(f3, 'file'), all_T3 = [all_T3; readtable(f3)]; end %#ok<AGROW>
    end
    
    if ~isempty(all_T1)
        writetable(all_T1, fullfile(overallDir, 'AllRuns_Exp1_Combined.csv'));
        G1 = groupsummary(all_T1, {'DriveMode', 'MicrostepDiv', 'Freq_Hz', 'Theory_rad_s'}, {'mean', 'std'}, 'MeasMean_rad_s');
        writetable(G1, fullfile(overallDir, 'Overall_MeanSD_Exp1.csv'));
        
        % พล็อตกราฟรวมค่าเฉลี่ย ± SD ของ Exp 1 จากทั้ง 3 รอบ
        fig1 = figure('Visible', 'off', 'Position', [100, 100, 1000, 600], 'Color', 'w');
        hold on; grid on; box on;
        colors = lines(size(modes, 1));
        for m = 1:size(modes, 1)
            modeName = modes{m, 1};
            subG = G1(strcmp(G1.DriveMode, modeName), :);
            if ~isempty(subG)
                errorbar(subG.Freq_Hz, subG.mean_MeasMean_rad_s, subG.std_MeasMean_rad_s, '-o', 'Color', colors(m,:), 'LineWidth', 1.6, 'DisplayName', sprintf('%s (Meas)', strrep(modeName, '_', ' ')));
                plot(subG.Freq_Hz, subG.Theory_rad_s, '--', 'Color', colors(m,:), 'LineWidth', 1.1, 'DisplayName', sprintf('%s (Theory)', strrep(modeName, '_', ' ')));
            end
        end
        xlabel('Stepper Pulse Frequency (Hz)', 'FontWeight', 'bold');
        ylabel('Angular Velocity (rad/s)', 'FontWeight', 'bold');
        title('Overall Summary (3 Runs): Stepper Frequency vs Angular Velocity', 'FontWeight', 'bold');
        legend('Location', 'northwest', 'NumColumns', 2, 'FontSize', 8);
        exportgraphics(fig1, fullfile(overallDir, 'Overall_Exp1_Freq_vs_Speed.png'), 'Resolution', 300);
        close(fig1);
    end
    
    if ~isempty(all_T2_Thresh)
        writetable(all_T2_Thresh, fullfile(overallDir, 'AllRuns_Exp2_LossThreshold_Combined.csv'));
        G2 = groupsummary(all_T2_Thresh, {'DriveMode'}, {'mean', 'std'}, 'LossFreq_Hz');
        writetable(G2, fullfile(overallDir, 'Overall_MeanSD_Exp2_LossThreshold.csv'));
        
        fig2 = figure('Visible', 'off', 'Position', [100, 100, 800, 500], 'Color', 'w');
        bar(categorical(G2.DriveMode), G2.mean_LossFreq_Hz, 0.5); hold on; grid on;
        errorbar(categorical(G2.DriveMode), G2.mean_LossFreq_Hz, G2.std_LossFreq_Hz, 'k.', 'LineWidth', 1.5);
        ylabel('Loss Step Frequency (Hz)', 'FontWeight', 'bold');
        title('Overall Comparison (3 Runs): Loss Step Threshold by Drive Mode', 'FontWeight', 'bold');
        exportgraphics(fig2, fullfile(overallDir, 'Overall_Exp2_LossThreshold_Bar.png'), 'Resolution', 300);
        close(fig2);
    end
    
    if ~isempty(all_T3)
        writetable(all_T3, fullfile(overallDir, 'AllRuns_Exp3_Acceleration_Combined.csv'));
        G3 = groupsummary(all_T3, {'DriveMode', 'Accel_Hz_per_s'}, {'mean', 'std'}, {'MaxFreq_Hz', 'MaxSpeed_rad_s'});
        writetable(G3, fullfile(overallDir, 'Overall_MeanSD_Exp3_Acceleration.csv'));
        
        fig3 = figure('Visible', 'off', 'Position', [100, 100, 800, 500], 'Color', 'w');
        errorbar(G3.Accel_Hz_per_s, G3.mean_MaxFreq_Hz, G3.std_MaxFreq_Hz, '-o', 'LineWidth', 1.8, 'MarkerSize', 7);
        grid on;
        xlabel('Acceleration Rate (Hz/s)', 'FontWeight', 'bold');
        ylabel('Max Achievable Frequency before Loss Step (Hz)', 'FontWeight', 'bold');
        title(sprintf('Overall Comparison (3 Runs): Acceleration vs Max Frequency (%s)', modes{exp3_mode_idx, 1}), 'FontWeight', 'bold');
        exportgraphics(fig3, fullfile(overallDir, 'Overall_Exp3_Accel_vs_MaxFreq.png'), 'Resolution', 300);
        close(fig3);
    end
end