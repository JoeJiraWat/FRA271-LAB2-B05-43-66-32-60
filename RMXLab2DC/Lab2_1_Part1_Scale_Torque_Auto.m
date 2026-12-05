%% ========================================================================
%  FRA271 - Lab 2.1: DC Motor (Part 1 - Scale Torque & H-Bridge Auto Logger)
%  รับค่าน้ำหนักจากตาชั่งดิจิทัลแบบ Interactive Loop + บันทึกข้อมูล Simulink
% =========================================================================
clear; clc;

%% 1. ตั้งค่า Path และพารามิเตอร์ (แก้ไข Path ตรงนี้ได้ทันที)
baseDir     = 'C:\RMXLab2DC\ResultPart1Scaletorque';          % โฟลเดอร์หลักสำหรับเก็บข้อมูล
modelPath   = 'C:\RMXLab2DC\Model\MotorXploer.slx';     % <-- แก้ Path ไฟล์ MotorXploer ของคุณตรงนี้
comPort     = 'COM3';
baudRate    = '2000000';
% ค่าคงที่ทางกายภาพและเซนเซอร์
r_arm       = 0.132;        % ระยะแขนโมเมนต์ 13.2 cm = 0.132 m
g           = 9.81;         % ความเร่งโน้มถ่วง (m/s^2)
V_supply    = 12.0;         % แรงดันไฟเลี้ยงมอเตอร์ (V)
adc_zero_I  = 2595;         % ค่า ADC ดิบของ Current (PA1) ตอนมอเตอร์หยุดนิ่ง (0 A)
V_ref       = 3.3;          % แรงดันอ้างอิง ADC ของ STM32G474RE (V)
adc_max     = 4095;         % ความละเอียด 12-bit ADC
sens_WCS    = 0.066;        % Sensitivity ของ WCS1700 (V/A)

% กำหนดเงื่อนไขการทดลอง
numRuns     = 3;            % จำนวนรอบการทดลองซ้ำ (Run_1 ถึง Run_3)
pwm_list    = [0, 16384, 32768, 49151, 65535];      % 0%, 25%, 50%, 75%, 100% Duty Cycle
freq_const  = 2000;         % ความถี่ PWM คงที่สำหรับการทดสอบแรงบิด (Hz)
sampleTime  = 3.0;          % เวลาบันทึกต่อ 1 จุด (วินาที)

%% 2. สร้างโฟลเดอร์หลัก (ไม่สร้างซ้ำ) และสร้าง Session ใหม่แยกขาดจากข้อมูลเก่า
subFolders = {'Part1_Scale_Torque', 'Part2_Auto_Sweep_FFT', 'Final_Results_Graphs'};
for i = 1:length(subFolders)
    targetDir = fullfile(baseDir, subFolders{i});
    if ~exist(targetDir, 'dir')
        mkdir(targetDir);
    end
end
part1Root = fullfile(baseDir, 'Part1_Scale_Torque');

% หาหมายเลข Session ถัดไป เพื่อไม่นำข้อมูลเก่ามาปนกัน
sessionNum = 1;
while exist(fullfile(part1Root, sprintf('Session_%02d', sessionNum)), 'dir')
    sessionNum = sessionNum + 1;
end
sessionName = sprintf('Session_%02d', sessionNum);
part1Dir    = fullfile(part1Root, sessionName);
mkdir(part1Dir);

% บันทึกชื่อ Session ล่าสุดไว้ให้ Part 2 ดึงไปใช้เฉพาะชุดนี้
save(fullfile(part1Root, 'Latest_Session_Info.mat'), 'sessionName', 'part1Dir');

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

% เปิด Log Signal บน SrcPortHandle ของเส้นสัญญาณหลัก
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

%% 4. Loop การเก็บข้อมูล + กรอกค่าน้ำหนักจากตาชั่ง
fprintf('====================================================\n');
fprintf('เริ่มการทดลอง Part 1 [%s] (R = %.3f m)\n', sessionName, r_arm);
fprintf('โฟลเดอร์เก็บข้อมูล: %s\n', part1Dir);
fprintf('คำแนะนำ: วางก้านสัมผัสตาชั่งและกด Tare (0.00 g) ก่อนเริ่ม\n');
fprintf('====================================================\n');

hBridgeModes = {'SignMagnitude', 'LockedAntiPhase'};

for mIdx = 1:length(hBridgeModes)
    modeName = hBridgeModes{mIdx};
    fprintf('\n>>> กรุณาตั้งสายบน Cytron MDD20A เป็นโหมด: [ %s ] <<<\n', modeName);
    input('เมื่อปรับโหมดเรียบร้อยแล้ว กด Enter เพื่อเริ่มเก็บข้อมูล... ');

    for runIdx = 1:numRuns
        runFolder = fullfile(part1Dir, modeName, sprintf('Run_%d', runIdx));
        mkdir(runFolder);

        summaryTable = [];

        for pIdx = 1:length(pwm_list)
            pwmVal = pwm_list(pIdx);
            dutyPct = (pwmVal / 65535) * 100;
            fileName = fullfile(runFolder, sprintf('Duty_%03d_pct.mat', round(dutyPct)));

            % ล้างข้อมูลค้างใน Workspace และ Data Inspector ก่อนรันจุดใหม่
                     % ล้างข้อมูลค้างใน Workspace และ Data Inspector ก่อนรันจุดใหม่
            clear simOut logs omega_ts curr_ts;
            Simulink.sdi.clear;

            % ---- แปลงค่า PWM ตามโหมด H-Bridge ----
            % SM : duty = dutyPct ตรง ๆ, หยุดที่ 0
            % LAP: V = Vs*(2D-1) -> หยุดที่ D = 50%, ไล่ไปทางทิศที่กดตาชั่ง
            if strcmp(modeName, 'LockedAntiPhase')
                pwmCmd  = round(65535 * (0.5 - dutyPct/200));  % 0%->32768, 100%->0
                pwmIdle = 32768;
            else
                pwmCmd  = pwmVal;
                pwmIdle = 0;
            end

            set_param([modelName '/PWM Range'], 'Value', num2str(pwmCmd));
            set_param([modelName '/Motor Frequency'], 'Value', num2str(freq_const));

            fprintf('\n[%s | %s | Run %d/%d] Duty(effective) = %.0f%% (PWM cmd = %d)...\n', ...
                    sessionName, modeName, runIdx, numRuns, dutyPct, pwmCmd);

            simOut = sim(modelName);
            set_param([modelName '/PWM Range'], 'Value', num2str(pwmIdle));

            set_param([modelName '/PWM Range'], 'Value', num2str(pwmCmd));
            set_param([modelName '/Motor Frequency'], 'Value', num2str(freq_const));
            ...
            simOut = sim(modelName);
            set_param([modelName '/PWM Range'], 'Value', num2str(pwmIdle));   % เดิมเป็น '0' ซึ่งใน LAP = เต็มกำลัง!'0');
            V_curr    = (adc_I_raw - adc_zero_I) * (V_ref / adc_max);
            I_signed  = V_curr / sens_WCS;
            I_amp     = abs(I_signed);
            ...
            I_avg     = abs(mean(I_signed(idxSS)));
                weight_g = input(sprintf('   >> กรอกค่าน้ำหนักที่อ่านได้บนตาชั่ง (กรัม) สำหรับ Duty %.0f%%: ', dutyPct));
                if isnumeric(weight_g) && isscalar(weight_g) && ~isnan(weight_g)
                    break;
                end
                fprintf('   ! กรุณากรอกเป็นตัวเลขเท่านั้น (เช่น 125.5)\n');
            end

            logs = simOut.logsout;
            omega_ts = logs.getElement('Motor Angular Velocity').Values;
            curr_ts  = logs.getElement('Current (PA1)').Values;

            t_vec     = omega_ts.Time;
            omega_raw = double(omega_ts.Data);
            adc_I_raw = double(curr_ts.Data);

            % แปลงหน่วยทางกายภาพ (Signal Conditioning)
            V_curr    = (adc_I_raw - adc_zero_I) * (V_ref / adc_max);
            I_amp     = abs(V_curr / sens_WCS);     % กระแสไฟฟ้า (A)
            F_newton  = (weight_g / 1000) * g;      % แรงกด (N)
            Torque_Nm = F_newton * r_arm;           % แรงบิด (Nm) ที่ R = 0.132 m

            idxSS     = round(length(t_vec)*0.5):length(t_vec);
            omega_avg = mean(omega_raw(idxSS));
            I_avg     = mean(I_amp(idxSS));
            V_eff     = V_supply * (dutyPct / 100);
            P_in      = V_eff * I_avg;
            P_out     = Torque_Nm * abs(omega_avg);
            Eff_pct   = 0;
            if P_in > 0
                Eff_pct = (P_out / P_in) * 100;
            end

            save(fileName, 't_vec', 'omega_raw', 'adc_I_raw', 'I_amp', ...
                 'weight_g', 'F_newton', 'Torque_Nm', 'r_arm', 'omega_avg', 'I_avg', ...
                 'P_in', 'P_out', 'Eff_pct', 'dutyPct', 'pwmVal', 'modeName', 'runIdx');

            fprintf('   -> บันทึกสำเร็จ: F = %.3f N | Torque = %.4f Nm | I = %.3f A | w = %.2f rad/s\n', ...
                    F_newton, Torque_Nm, I_avg, omega_avg);

            summaryTable = [summaryTable; dutyPct, weight_g, F_newton, Torque_Nm, omega_avg, I_avg, P_in, P_out, Eff_pct]; %#ok<AGROW>
        end

        if ~isempty(summaryTable)
            T_run = array2table(summaryTable, 'VariableNames', ...
                {'Duty_pct', 'Weight_g', 'Force_N', 'Torque_Nm', 'Omega_rad_s', 'Current_A', 'Pin_W', 'Pout_W', 'Efficiency_pct'});
            save(fullfile(runFolder, 'Summary_Run.mat'), 'T_run');
        end
    end
end

fprintf('\n=== เสร็จสิ้นการเก็บข้อมูล Part 1 [%s] ทั้งหมด! ===\n', sessionName);