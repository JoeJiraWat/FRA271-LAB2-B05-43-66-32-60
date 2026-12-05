%% ========================================================================
%  FRA271 - Lab 2.1: DC Motor (Part 2 - Auto Sweep, FFT, Filter & Plotting)
%  เก็บข้อมูล PWM Frequency Sweep อัตโนมัติ + ประมวลผลและพล็อตกราฟทั้งหมด
% =========================================================================
clear; clc; close all;

%% 1. ตั้งค่า Path และพารามิเตอร์ (ให้ตรงกับ Part 1)
baseDir     = 'C:\RMXLab2DC\ResultPart1Scaletorque';          % โฟลเดอร์หลักสำหรับเก็บข้อมูล
modelPath   = 'C:\RMXLab2DC\Model\MotorXploer.slx';     % <-- แก้ Path ไฟล์ MotorXploer ของคุณตรงนี้
comPort     = 'COM3';
baudRate    = '2000000';
% ค่าคงที่ทางกายภาพและเซนเซอร์
r_arm       = 0.132;        % ระยะแขนโมเมนต์ 13.2 cm = 0.132 m
V_supply    = 12.0;         % แรงดันไฟเลี้ยงมอเตอร์ (V)
adc_zero_I  = 2595;         % ค่า ADC ดิบของ Current (PA1) ตอน 0 A
V_ref       = 3.3;
adc_max     = 4095;
sens_WCS    = 0.066;        % Sensitivity ของ WCS1700 (V/A)

% เงื่อนไขการ Sweep อัตโนมัติ (No-Load: ปลดก้านออกจากตาชั่งให้มอเตอร์หมุนอิสระ)
numRuns     = 3;
freq_list   = [500, 2000, 15000];                   % ความถี่ PWM ต่ำ / กลาง / สูง (Hz)
duty_list   = [0, 20, 40, 60, 80, 100];             % Duty Cycle (%)
sampleTime  = 3.0;                                  % เวลาบันทึกต่อ 1 จุด (วินาที)

%% 2. ตรวจสอบโฟลเดอร์หลัก (ไม่สร้างซ้ำ) และสร้าง Session ใหม่แยกขาดจากข้อมูลเก่า
part1Root  = fullfile(baseDir, 'Part1_Scale_Torque');
part2Root  = fullfile(baseDir, 'Part2_Auto_Sweep_FFT');
resultRoot = fullfile(baseDir, 'Final_Results_Graphs');
dirs = {baseDir, part1Root, part2Root, resultRoot};
for i = 1:length(dirs)
    if ~exist(dirs{i}, 'dir')
        mkdir(dirs{i});
    end
end

% สร้างโฟลเดอร์ Session ใหม่สำหรับ Part 2 และ Final Results
sessionNum = 1;
while exist(fullfile(part2Root, sprintf('Session_%02d', sessionNum)), 'dir')
    sessionNum = sessionNum + 1;
end
p2SessionName = sprintf('Session_%02d', sessionNum);
part2Dir      = fullfile(part2Root, p2SessionName);
resultDir     = fullfile(resultRoot, p2SessionName);
mkdir(part2Dir);
mkdir(resultDir);

% ชี้ไปยัง Session ล่าสุดของ Part 1 (เพื่อไม่ให้ข้อมูลเก่าของ Part 1 มาปน)
latestInfoFile = fullfile(part1Root, 'Latest_Session_Info.mat');
if exist(latestInfoFile, 'file')
    info = load(latestInfoFile);
    part1Dir = info.part1Dir;
    fprintf('ดึงข้อมูล Part 1 จากชุดล่าสุด: %s\n', info.sessionName);
else
    part1Dir = part1Root;
    fprintf('คำเตือน: ไม่พบไฟล์ Latest_Session_Info.mat จะประมวลผลเฉพาะกราฟของ Part 2\n');
end

%% 3. โหลดและตั้งค่า Simulink Model
[~, modelName, ~] = fileparts(modelPath);
if ~bdIsLoaded(modelName)
    load_system(modelPath);
end

serialSetupBlk = find_system(modelName, 'MaskType', 'amg_usbconverter_n_connect');
if ~isempty(serialSetupBlk)
    set_param(serialSetupBlk{1}, 'Port', comPort, 'BaudRate', baudRate);
end
set_param(modelName, 'SolverType', 'Fixed-step', 'Solver', 'FixedStepDiscrete', ...
          'StopTime', num2str(sampleTime));

logSignals = {'Motor Angular Velocity', 'Current (PA1)', 'PWM Range (echo)'};
lines = find_system(modelName, 'FindAll', 'on', 'Type', 'line');
for k = 1:length(lines)
    sigName = get_param(lines(k), 'Name');
    if ismember(sigName, logSignals)
        srcPort = get_param(lines(k), 'SrcPortHandle');
        if srcPort ~= -1
            set_param(srcPort, 'DataLogging', 'on');
        end
    end
end
set_param(modelName, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

%% 4. รันเก็บข้อมูล No-Load PWM Frequency & Duty Cycle Sweep อัตโนมัติ
fprintf('====================================================\n');
fprintf('เริ่มการทดลอง Part 2 [%s]: Auto PWM Sweep (No-Load)\n', p2SessionName);
fprintf('โฟลเดอร์เก็บข้อมูล: %s\n', part2Dir);
fprintf('คำแนะนำ: ปลดก้านออกจากตาชั่งให้มอเตอร์หมุนอิสระ\n');
fprintf('====================================================\n');
input('กด Enter เพื่อเริ่มรันอัตโนมัติทั้ง 3 รอบ... ');

for runIdx = 1:numRuns
    runFolder = fullfile(part2Dir, sprintf('Run_%d', runIdx));
    mkdir(runFolder);

    for fIdx = 1:length(freq_list)
        f_pwm = freq_list(fIdx);
        for dIdx = 1:length(duty_list)
            dutyPct = duty_list(dIdx);
            pwmVal  = round((dutyPct / 100) * 65535);
            fileName = fullfile(runFolder, sprintf('Freq_%dHz_Duty_%03d.mat', f_pwm, dutyPct));

            % ล้างข้อมูลค้างใน Workspace และ Data Inspector ก่อนรันจุดใหม่
            clear simOut logs omega_ts curr_ts;
            Simulink.sdi.clear;

            set_param([modelName '/PWM Range'], 'Value', num2str(pwmVal));
            set_param([modelName '/Motor Frequency'], 'Value', num2str(f_pwm));

            fprintf('[%s | Run %d/%d] Freq = %d Hz | Duty = %d%%...\n', ...
                    p2SessionName, runIdx, numRuns, f_pwm, dutyPct);
            simOut = sim(modelName);

            logs     = simOut.logsout;
            omega_ts = logs.getElement('Motor Angular Velocity').Values;
            curr_ts  = logs.getElement('Current (PA1)').Values;

            t_vec     = omega_ts.Time;
            omega_raw = double(omega_ts.Data);
            adc_I_raw = double(curr_ts.Data);

            V_curr    = (adc_I_raw - adc_zero_I) * (V_ref / adc_max);
            I_amp     = abs(V_curr / sens_WCS);

            idxSS     = round(length(t_vec)*0.5):length(t_vec);
            omega_avg = mean(omega_raw(idxSS));
            I_avg     = mean(I_amp(idxSS));

            save(fileName, 't_vec', 'omega_raw', 'adc_I_raw', 'I_amp', ...
                 'omega_avg', 'I_avg', 'f_pwm', 'dutyPct', 'pwmVal', 'runIdx');
        end
    end
end

set_param([modelName '/PWM Range'], 'Value', '0');

%% 5. ประมวลผลข้อมูลเฉพาะชุดปัจจุบัน + สร้างกราฟและบันทึกผลลัพธ์
fprintf('\nกำลังประมวลผลข้อมูลและสร้างกราฟทั้งหมดลงใน %s ...\n', resultDir);

sm_Tables = cell(1, numRuns);
la_Tables = cell(1, numRuns);
for r = 1:numRuns
    f_sm = fullfile(part1Dir, 'SignMagnitude', sprintf('Run_%d', r), 'Summary_Run.mat');
    f_la = fullfile(part1Dir, 'LockedAntiPhase', sprintf('Run_%d', r), 'Summary_Run.mat');
    if exist(f_sm, 'file'), tmp = load(f_sm); sm_Tables{r} = table2array(tmp.T_run); end
    if exist(f_la, 'file'), tmp = load(f_la); la_Tables{r} = table2array(tmp.T_run); end
end

validSM = sm_Tables(~cellfun('isempty', sm_Tables));
validLA = la_Tables(~cellfun('isempty', la_Tables));

Kt_Nm_per_A      = NaN;
Stall_Torque_Nm  = NaN;
Max_Eff_pct      = NaN;
Torque_at_MaxEff = NaN;

if ~isempty(validSM)
    meanSM = mean(cat(3, validSM{:}), 3);
    stdSM  = std(cat(3, validSM{:}), 0, 3);

    Duty_sm   = meanSM(:, 1);
    Torque_sm = meanSM(:, 4);
    Omega_sm  = meanSM(:, 5);
    Curr_sm   = meanSM(:, 6);
    Pout_sm   = meanSM(:, 8);
    Eff_sm    = meanSM(:, 9);

    p_Kt = polyfit(Curr_sm, Torque_sm, 1);
    Kt_Nm_per_A = p_Kt(1);
    Stall_Torque_Nm = max(Torque_sm);
    [Max_Eff_pct, idxMaxEff] = max(Eff_sm);
    Torque_at_MaxEff = Torque_sm(idxMaxEff);

    fig1 = figure('Name', 'Motor Characteristic Curves', 'Position', [100, 100, 1000, 750]);
    subplot(2,2,1);
    errorbar(Torque_sm, Omega_sm, stdSM(:,5), '-o', 'LineWidth', 1.5);
    xlabel('Torque \tau (Nm)'); ylabel('Angular Velocity \omega (rad/s)');
    title(sprintf('Speed vs Torque (R = %.3f m)', r_arm)); grid on;

    subplot(2,2,2);
    errorbar(Torque_sm, Curr_sm, stdSM(:,6), '-s', 'LineWidth', 1.5); hold on;
    plot(Torque_sm, (Torque_sm - p_Kt(2))/Kt_Nm_per_A, '--r', 'LineWidth', 1.2);
    xlabel('Torque \tau (Nm)'); ylabel('Current I (A)');
    title(sprintf('Current vs Torque (K_t = %.4f Nm/A)', Kt_Nm_per_A));
    legend('Measured', 'Linear Fit', 'Location', 'best'); grid on;

    subplot(2,2,3);
    plot(Torque_sm, Pout_sm, '-^', 'LineWidth', 1.5);
    xlabel('Torque \tau (Nm)'); ylabel('Mechanical Power P_{out} (W)');
    title('Output Power vs Torque'); grid on;

    subplot(2,2,4);
    plot(Torque_sm, Eff_sm, '-d', 'LineWidth', 1.5); hold on;
    plot(Torque_at_MaxEff, Max_Eff_pct, 'rp', 'MarkerSize', 12, 'MarkerFaceColor', 'r');
    xlabel('Torque \tau (Nm)'); ylabel('Efficiency \eta (%)');
    title(sprintf('Efficiency vs Torque (Max = %.2f%% @ %.4f Nm)', Max_Eff_pct, Torque_at_MaxEff));
    grid on;

    saveas(fig1, fullfile(resultDir, 'Fig1_Motor_Characteristics.png'));

    if ~isempty(validLA)
        meanLA = mean(cat(3, validLA{:}), 3);
        fig2 = figure('Name', 'H-Bridge Modes Comparison', 'Position', [150, 150, 950, 420]);
        subplot(1,2,1);
        plot(Duty_sm, Omega_sm, '-o', meanLA(:,1), meanLA(:,5), '-s', 'LineWidth', 1.5);
        xlabel('Duty Cycle (%)'); ylabel('Speed \omega (rad/s)');
        title('Speed: Sign-Magnitude vs Locked Anti-Phase');
        legend('Sign-Magnitude', 'Locked Anti-Phase', 'Location', 'best'); grid on;

        subplot(1,2,2);
        plot(Duty_sm, Curr_sm, '-o', meanLA(:,1), meanLA(:,6), '-s', 'LineWidth', 1.5);
        xlabel('Duty Cycle (%)'); ylabel('Current I (A)');
        title('Current: Sign-Magnitude vs Locked Anti-Phase');
        legend('Sign-Magnitude', 'Locked Anti-Phase', 'Location', 'best'); grid on;

        saveas(fig2, fullfile(resultDir, 'Fig2_HBridge_Comparison.png'));
    end
end

% --- 5.2 ประมวลผล Part 2: ผลของ PWM Frequency & Duty Cycle ---
Speed_mat = zeros(length(freq_list), length(duty_list));
Curr_mat  = zeros(length(freq_list), length(duty_list));

for fIdx = 1:length(freq_list)
    f_pwm = freq_list(fIdx);
    for dIdx = 1:length(duty_list)
        dutyPct = duty_list(dIdx);
        w_runs = []; i_runs = [];
        for r = 1:numRuns
            fn = fullfile(part2Dir, sprintf('Run_%d', r), sprintf('Freq_%dHz_Duty_%03d.mat', f_pwm, dutyPct));
            if exist(fn, 'file')
                d = load(fn);
                w_runs(end+1) = d.omega_avg; %#ok<AGROW>
                i_runs(end+1) = d.I_avg;     %#ok<AGROW>
            end
        end
        if ~isempty(w_runs)
            Speed_mat(fIdx, dIdx) = mean(w_runs);
            Curr_mat(fIdx, dIdx)  = mean(i_runs);
        end
    end
end

fig3 = figure('Name', 'PWM Frequency & Duty Cycle Effects', 'Position', [200, 200, 950, 420]);
subplot(1,2,1); hold on;
for fIdx = 1:length(freq_list)
    plot(duty_list, Speed_mat(fIdx, :), '-o', 'LineWidth', 1.5, 'DisplayName', sprintf('%d Hz', freq_list(fIdx)));
end
xlabel('Duty Cycle (%)'); ylabel('Angular Velocity \omega (rad/s)');
title('Speed vs Duty Cycle at Different PWM Frequencies');
legend('show', 'Location', 'best'); grid on;

subplot(1,2,2); hold on;
for fIdx = 1:length(freq_list)
    plot(duty_list, Curr_mat(fIdx, :), '-s', 'LineWidth', 1.5, 'DisplayName', sprintf('%d Hz', freq_list(fIdx)));
end
xlabel('Duty Cycle (%)'); ylabel('Current I (A)');
title('Current vs Duty Cycle at Different PWM Frequencies');
legend('show', 'Location', 'best'); grid on;

saveas(fig3, fullfile(resultDir, 'Fig3_PWM_Freq_Duty_Effects.png'));

% --- 5.3 ทำ FFT และออกแบบ Low-Pass Filter + Bode Plot (ใช้ pi ของ MATLAB) ---
fig4 = figure('Name', 'FFT Analysis of Angular Velocity', 'Position', [250, 100, 900, 650]);
for fIdx = 1:length(freq_list)
    f_pwm = freq_list(fIdx);
    fn_fft = fullfile(part2Dir, 'Run_1', sprintf('Freq_%dHz_Duty_060.mat', f_pwm));
    if exist(fn_fft, 'file')
        d = load(fn_fft);
        dt = mean(diff(d.t_vec));
        Fs = 1 / dt;
        sig = d.omega_raw - mean(d.omega_raw);
        L = length(sig);
        Y = fft(sig);
        P2 = abs(Y / L);
        P1 = P2(1:floor(L/2)+1);
        P1(2:end-1) = 2 * P1(2:end-1);
        f_axis = Fs * (0:floor(L/2)) / L;

        subplot(length(freq_list), 1, fIdx);
        plot(f_axis, P1, 'LineWidth', 1.2);
        xlabel('Frequency (Hz)'); ylabel('|P1(f)|');
        title(sprintf('Single-Sided Amplitude Spectrum (PWM = %d Hz, Duty = 60%%)', f_pwm));
        xlim([0 min(Fs/2, 500)]); grid on;
    end
end
saveas(fig4, fullfile(resultDir, 'Fig4_Speed_FFT_Spectrum.png'));

% ออกแบบ 1st-Order Low-Pass Filter โดยใช้ค่า pi ของ MATLAB
fc = 10;                    % จุดตัดความถี่ (Hz)
wc = 2 * pi * fc;           % ใช้ pi ของ MATLAB โดยตรง
LPF_sys = tf(wc, [1 wc]);   % Transfer Function: wc / (s + wc)

fn_sample = fullfile(part2Dir, 'Run_1', sprintf('Freq_%dHz_Duty_060.mat', freq_list(1)));
if exist(fn_sample, 'file')
    d = load(fn_sample);
    omega_filtered = lsim(LPF_sys, d.omega_raw, d.t_vec);

    fig5 = figure('Name', 'Low-Pass Filter & Bode Plot', 'Position', [300, 150, 950, 450]);
    subplot(1,2,1);
    plot(d.t_vec, d.omega_raw, 'Color', [0.7 0.7 0.7], 'DisplayName', 'Raw Signal'); hold on;
    plot(d.t_vec, omega_filtered, 'b', 'LineWidth', 1.6, 'DisplayName', sprintf('Filtered (fc = %d Hz)', fc));
    xlabel('Time (s)'); ylabel('Angular Velocity \omega (rad/s)');
    title('Raw vs Filtered Motor Speed');
    legend('show', 'Location', 'best'); grid on;

    subplot(1,2,2);
    bode(LPF_sys);
    title(sprintf('Bode Plot of Low-Pass Filter (f_c = %d Hz)', fc));
    grid on;

    saveas(fig5, fullfile(resultDir, 'Fig5_LowPassFilter_and_Bode.png'));
end

% --- 5.4 บันทึกค่าพารามิเตอร์สรุปทั้งหมดลงไฟล์ Final_Analysis_Summary.mat ---
save(fullfile(resultDir, 'Final_Analysis_Summary.mat'), ...
     'r_arm', 'Kt_Nm_per_A', 'Stall_Torque_Nm', 'Max_Eff_pct', 'Torque_at_MaxEff', ...
     'Speed_mat', 'Curr_mat', 'freq_list', 'duty_list', 'fc');

fprintf('\n=== ประมวลผลเสร็จสมบูรณ์! [%s] (R = %.3f m) ===\n', p2SessionName, r_arm);
fprintf('ค่า Torque Constant (Kt) = %.4f Nm/A\n', Kt_Nm_per_A);
fprintf('ค่า Stall Torque         = %.4f Nm\n', Stall_Torque_Nm);
fprintf('ประสิทธิภาพสูงสุด @12V   = %.2f%% (ที่ Torque = %.4f Nm)\n', Max_Eff_pct, Torque_at_MaxEff);
fprintf('บันทึกกราฟทั้งหมดไว้ที่: %s\n', resultDir);