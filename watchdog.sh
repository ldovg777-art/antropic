#!/bin/sh
# watchdog.sh v3.1 - Улучшенный сторожевой таймер
# - NEW: Таймаут ожидания первого heartbeat (60 сек)
# - FIX: Добавлен fallback для проверки порта без nc
# - FIX: Проверка успешности запуска процессов
# - FIX: Улучшено логирование
# - Heartbeat проверка для adam_step
# - Проверка ответа сервера (TCP connect)
# - Интервал проверки 30 секунд

# Пути к исполняемым файлам
SERVER_BIN="./iter_modbus_server_arm"
WORKER_BIN="./adam_step"

# Лог файлы
LOG_FILE="/home/root/watchdog.log"
LOG_FILE_OLD="/home/root/watchdog.log.old"
WORKER_OUT="/home/root/worker_out.log"
WORKER_OUT_OLD="/home/root/worker_out.log.old"
WORKER_ERR="/home/root/worker_err.log"
WORKER_ERR_OLD="/home/root/worker_err.log.old"

# Heartbeat параметры
HEARTBEAT_FILE="/tmp/adam_step.heartbeat"
WORKER_START_FILE="/tmp/adam_step.start_time"
MAX_HEARTBEAT_AGE=120  # секунд
FIRST_HEARTBEAT_TIMEOUT=60  # секунд ожидания первого heartbeat после запуска

# Сервер параметры
SERVER_PORT=1502  # Порт Modbus TCP сервера

# Максимальный размер лог-файлов (1 MB)
MAX_LOG_SIZE=1048576

# Таймаут проверки запуска (секунды)
STARTUP_CHECK_TIMEOUT=5

# Функция логирования с timestamp
log_msg() {
    echo "$(date '+%Y-%m-%d %H:%M:%S'): $1" >> "$LOG_FILE"
}

# Функция ротации лог-файла
rotate_log() {
    log_file="$1"
    log_old="$2"
    if [ -f "$log_file" ]; then
        size=$(stat -c%s "$log_file" 2>/dev/null || echo 0)
        if [ "$size" -gt "$MAX_LOG_SIZE" ]; then
            mv "$log_file" "$log_old"
            log_msg "Rotated log: $log_file"
        fi
    fi
}

# Функция проверки TCP порта (с fallback)
check_tcp_port() {
    port="$1"
    
    # Метод 1: netcat (nc)
    if command -v nc > /dev/null 2>&1; then
        if nc -z -w 2 127.0.0.1 "$port" 2>/dev/null; then
            return 0
        else
            return 1
        fi
    fi
    
    # Метод 2: /dev/tcp (bash-specific, может не работать в sh)
    if [ -e /dev/tcp ]; then
        if (echo > /dev/tcp/127.0.0.1/"$port") 2>/dev/null; then
            return 0
        fi
    fi
    
    # Метод 3: Python (если доступен)
    if command -v python3 > /dev/null 2>&1; then
        if python3 -c "import socket; s=socket.socket(); s.settimeout(2); s.connect(('127.0.0.1',$port)); s.close()" 2>/dev/null; then
            return 0
        else
            return 1
        fi
    fi
    
    if command -v python > /dev/null 2>&1; then
        if python -c "import socket; s=socket.socket(); s.settimeout(2); s.connect(('127.0.0.1',$port)); s.close()" 2>/dev/null; then
            return 0
        else
            return 1
        fi
    fi
    
    # Метод 4: проверка через /proc/net/tcp (Linux-specific)
    if [ -f /proc/net/tcp ]; then
        # Конвертируем порт в hex (little-endian для отображения)
        port_hex=$(printf '%04X' "$port")
        if grep -q ":$port_hex " /proc/net/tcp 2>/dev/null; then
            return 0
        fi
    fi
    
    # Fallback: если не можем проверить, считаем что OK (чтобы не убивать процесс)
    log_msg "WARNING: Cannot verify port $port (no suitable tool). Assuming OK."
    return 0
}

# Функция запуска сервера с проверкой
start_server() {
    log_msg "Starting Server..."
    $SERVER_BIN > /dev/null 2>&1 &
    server_pid=$!
    
    # Ждём и проверяем, что процесс запустился
    sleep "$STARTUP_CHECK_TIMEOUT"
    
    if kill -0 "$server_pid" 2>/dev/null; then
        log_msg "Server started successfully (PID: $server_pid)"
        return 0
    else
        log_msg "ERROR: Server failed to start!"
        return 1
    fi
}

# Функция запуска воркера с проверкой
start_worker() {
    log_msg "Starting Worker..."
    
    # Очищаем старый heartbeat и записываем время запуска
    rm -f "$HEARTBEAT_FILE"
    date +%s > "$WORKER_START_FILE"
    
    # Запускаем с перенаправлением вывода
    $WORKER_BIN >> "$WORKER_OUT" 2>> "$WORKER_ERR" &
    worker_pid=$!
    
    # Ждём и проверяем, что процесс запустился
    sleep "$STARTUP_CHECK_TIMEOUT"
    
    if kill -0 "$worker_pid" 2>/dev/null; then
        log_msg "Worker started successfully (PID: $worker_pid)"
        return 0
    else
        log_msg "ERROR: Worker failed to start! Check $WORKER_ERR for details."
        rm -f "$WORKER_START_FILE"
        return 1
    fi
}

# Функция проверки heartbeat воркера
check_heartbeat() {
    now=$(date +%s)
    
    if [ -f "$HEARTBEAT_FILE" ]; then
        # Heartbeat существует - проверяем возраст
        last_beat=$(cat "$HEARTBEAT_FILE" 2>/dev/null || echo 0)
        age=$((now - last_beat))
        
        if [ "$age" -gt "$MAX_HEARTBEAT_AGE" ]; then
            log_msg "Worker STALE (heartbeat age: ${age}s > ${MAX_HEARTBEAT_AGE}s). Killing..."
            pkill -9 -f adam_step
            rm -f "$HEARTBEAT_FILE"
            rm -f "$WORKER_START_FILE"
            return 1
        fi
        return 0
    fi
    
    # Heartbeat НЕ существует - проверяем таймаут первого heartbeat
    if [ -f "$WORKER_START_FILE" ]; then
        start_time=$(cat "$WORKER_START_FILE" 2>/dev/null || echo "$now")
        running_time=$((now - start_time))
        
        if [ "$running_time" -gt "$FIRST_HEARTBEAT_TIMEOUT" ]; then
            log_msg "Worker HUNG (no heartbeat after ${running_time}s > ${FIRST_HEARTBEAT_TIMEOUT}s). Killing..."
            pkill -9 -f adam_step
            rm -f "$HEARTBEAT_FILE"
            rm -f "$WORKER_START_FILE"
            return 1
        fi
        # Ещё ждём первый heartbeat
        return 0
    fi
    
    # Нет ни heartbeat, ни start_time - странная ситуация, пересоздадим start_time
    log_msg "WARNING: No heartbeat and no start_time. Resetting..."
    date +%s > "$WORKER_START_FILE"
    return 0
}

# Функция проверки ответа сервера
check_server_response() {
    if ! check_tcp_port "$SERVER_PORT"; then
        log_msg "Server not responding on port $SERVER_PORT"
        return 1
    fi
    return 0
}

# Функция проверки процесса по имени
check_process() {
    proc_name="$1"
    if pgrep -f "$proc_name" > /dev/null 2>&1; then
        return 0
    else
        return 1
    fi
}

# === MAIN ===

log_msg "--- Watchdog v3.1 Started ---"
log_msg "Heartbeat file: $HEARTBEAT_FILE, max age: ${MAX_HEARTBEAT_AGE}s"
log_msg "First heartbeat timeout: ${FIRST_HEARTBEAT_TIMEOUT}s"
log_msg "Server port: $SERVER_PORT"
log_msg "Startup check timeout: ${STARTUP_CHECK_TIMEOUT}s"

# Счётчики для отслеживания перезапусков
server_restarts=0
worker_restarts=0

while true; do
    # Ротация логов при превышении размера
    rotate_log "$LOG_FILE" "$LOG_FILE_OLD"
    rotate_log "$WORKER_OUT" "$WORKER_OUT_OLD"
    rotate_log "$WORKER_ERR" "$WORKER_ERR_OLD"

    # 1. Проверка Сервера
    if ! check_process "iter_modbus_server_arm"; then
        log_msg "Server process is DOWN"
        if start_server; then
            server_restarts=$((server_restarts + 1))
            log_msg "Server restarted (total restarts: $server_restarts)"
        fi
    else
        # Сервер запущен - проверяем ответ на порту
        if ! check_server_response; then
            log_msg "Server process exists but not responding. Killing..."
            pkill -9 -f iter_modbus_server_arm
            sleep 2
            if start_server; then
                server_restarts=$((server_restarts + 1))
                log_msg "Server restarted after hang (total restarts: $server_restarts)"
            fi
        fi
    fi

    # 2. Проверка Воркера
    if ! check_process "adam_step"; then
        log_msg "Worker process is DOWN"
        if start_worker; then
            worker_restarts=$((worker_restarts + 1))
            log_msg "Worker restarted (total restarts: $worker_restarts)"
        fi
    else
        # Воркер запущен - проверяем heartbeat
        if ! check_heartbeat; then
            log_msg "Worker heartbeat check failed"
            sleep 2
            if start_worker; then
                worker_restarts=$((worker_restarts + 1))
                log_msg "Worker restarted after stale (total restarts: $worker_restarts)"
            fi
        fi
    fi

    # Пауза перед следующей проверкой (30 секунд)
    sleep 30
done
