# ====================================================================
# === IMPORTS
# ====================================================================
import machine
import time
import struct
import network
from umqtt.simple import MQTTClient # Biblioteca de MQTT
import ubinascii
import ssl # Importar a biblioteca SSL
import ujson # Importar uJSON para formatar a mensagem

# ====================================================================
# === CONFIGURAÇÕES GERAIS (MODIFIQUE AQUI)
# ====================================================================

# --- Configurações de Wi-Fi ---
# ATENÇÃO 1: Coloque seus dados do Wi-Fi
WIFI_SSID = "LAB"
WIFI_PASSWORD = "Lena11235813@"

# --- Configurações do Broker MQTT (HiveMQ Cloud) ---
MQTT_BROKER = "9d03e6bac4ce41078aca74b09c28c5ff.s1.eu.hivemq.cloud"
MQTT_PORT = 8883 # Porta segura TLS
MQTT_TOPIC = "pico/dados/temperatura" # Tópico para publicar

# --- Credenciais do HIVEMQ Cloud ---
# ATENÇÃO 2: Coloque o usuário e senha do HiveMQ Cloud
MQTT_USER = "E.R.A."
MQTT_PASSWORD = "4Kenergy"

# --- Configuração de Hardware RS485 (Modbus) ---
UART_ID = 1
BAUD_RATE = 115200
UART_TX_PIN = 8
UART_RX_PIN = 9
# Pino de controle de direção (DE/RE) do MAX485
DE_RE_PIN_NUM = 4 

# --- Configuração do Protocolo Modbus ---
SLAVE_ADDRESS = 0x50
FUNC_TEXT = 0x10
MODBUS_POLL_INTERVAL_S = 5 # Intervalo de publicação (segundos)

# ====================================================================
# === VARIÁVEIS GLOBAIS
# ====================================================================

# ID de cliente único para MQTT
CLIENT_ID = b"pico_w_" + ubinascii.hexlify(machine.unique_id())

# Variáveis globais para armazenar os dados
client = None
temp_sens1 = 0.0
temp_sens2 = 0.0

# Inicializa o pino DE/RE
DE_RE_PIN = machine.Pin(DE_RE_PIN_NUM, machine.Pin.OUT)

# ====================================================================
# === FUNÇÕES DE REDE E MQTT (de blink2.py)
# ====================================================================

def conectar_wifi():
    """Conecta o Pico W à rede Wi-Fi."""
    print(f"Conectando ao Wi-Fi: {WIFI_SSID}...")
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    wlan.connect(WIFI_SSID, WIFI_PASSWORD)
    
    max_wait = 10
    while max_wait > 0:
        if wlan.status() < 0 or wlan.status() >= 3:
            break
        max_wait -= 1
        print('Aguardando conexão...')
        time.sleep(1)
        
    if wlan.status() != 3:
        raise RuntimeError('Falha na conexão Wi-Fi')
    else:
        print('Conectado!')
        status = wlan.ifconfig()
        print(f'IP: {status[0]}')

def conectar_mqtt():
    """Conecta ao broker MQTT seguro (TLS) com parâmetros SSL explícitos."""
    try:
        print(f"Conectando ao Broker MQTT: {MQTT_BROKER}...")
        
        # Parâmetros extras para o SSL (TLS)
        ssl_params = {"server_hostname": MQTT_BROKER}

        c = MQTTClient(
            CLIENT_ID, 
            MQTT_BROKER, 
            port=MQTT_PORT,
            user=MQTT_USER,
            password=MQTT_PASSWORD,
            ssl=True,
            ssl_params=ssl_params
        )
        
        c.connect()
        print("Conectado com sucesso ao broker!")
        return c
    except OSError as e:
        print(f"Erro ao conectar ao MQTT: {e}")
        reiniciar_pico()
        
def publicar_mensagem(client, topic, msg):
    """Publica uma mensagem no tópico especificado."""
    try:
        client.publish(topic, msg)
        print(f"Publicado no tópico '{topic}': '{msg}'")
    except OSError as e:
        print(f"Erro ao publicar: {e}")
        print("Tentando reconectar...")
        reiniciar_pico()

def reiniciar_pico():
    """Reinicia o dispositivo em caso de falha grave."""
    print("Falha crítica. Reiniciando em 5 segundos...")
    time.sleep(5)
    machine.reset()

# ====================================================================
# === FUNÇÃO DE CRC16 MODBUS (de blink.py)
# ====================================================================

def modbus_crc16(buf: bytes) -> int:
    """
    Calcula o CRC16 Modbus (polinômio 0xA001) para um buffer de bytes.
    """
    crc = 0xFFFF
    for byte in buf:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc

# ====================================================================
# === CLASSE MESTRE RS485 (de blink.py)
# ====================================================================

class RS485_Master:
    """
    Classe para gerenciar a comunicação RS485 como mestre.
    """
    def __init__(self, uart_id, tx_pin, rx_pin, de_re_pin, baud_rate):
        self.de_re = de_re_pin
        self.baud_rate = baud_rate
        
        # Calcula o timeout inter-byte (padrão Modbus RTU 3.5T)
        char_time_us = (11 * 1_000_000) // self.baud_rate
        self.inter_byte_timeout_us = int(char_time_us * 3.5)
        self.inter_byte_timeout_ms = (self.inter_byte_timeout_us // 1000) + 1
        
        if self.inter_byte_timeout_ms < 2:
            self.inter_byte_timeout_ms = 2
            
        print(f"RS485: Baud={baud_rate}, Timeout Inter-byte={self.inter_byte_timeout_ms} ms")

        # Inicializa a UART
        self.uart = machine.UART(
            uart_id,
            baudrate=self.baud_rate,
            tx=tx_pin,
            rx=rx_pin,
            bits=8,
            parity=None,
            stop=1
        )
        
        # Inicia em modo Recepção (LOW)
        self._enable_rx()

    def _enable_tx(self):
        """Ativa o modo de Transmissão (DE=HIGH)"""
        self.de_re.value(1)

    def _enable_rx(self):
        """Ativa o modo de Recepção (RE=LOW)"""
        self.de_re.value(0)

    def _calculate_tx_wait_us(self, frame_len):
        """Calcula o tempo necessário para enviar todos os bytes fisicamente."""
        return (11 * frame_len * 1_000_000) // self.baud_rate

    def send_request(self, addr: int, func: int, payload: bytes = b'') -> int:
        """Monta, calcula o CRC e envia um quadro de requisição."""
        frame_no_crc = bytearray([addr, func])
        frame_no_crc.extend(payload)
        
        crc = modbus_crc16(frame_no_crc)
        frame = frame_no_crc
        frame.append(crc & 0xFF)        # CRC Lo
        frame.append((crc >> 8) & 0xFF) # CRC Hi

        if self.uart.any():
            self.uart.read()

        self._enable_tx()
        self.uart.write(frame)
        
        tx_wait_us = self._calculate_tx_wait_us(len(frame))
        time.sleep_us(tx_wait_us + 100) # +100us de margem
        
        self._enable_rx()
        return len(frame)

    def receive_response(self, initial_timeout_ms: int = 1000, max_len: int = 256) -> bytes | None:
        """Aguarda e lê uma resposta do barramento."""
        self._enable_rx()
        self.uart.init(timeout=initial_timeout_ms, timeout_char=self.inter_byte_timeout_ms)
        response = self.uart.read(max_len)
        return response

# ====================================================================
# === FUNÇÃO DE LÓGICA MODBUS (de blink.py)
# ====================================================================

def request_sensor(rs485_bus: RS485_Master, sensor_id: int, slave_id: int, function: int):
    """
    Envia uma requisição para um sensor e processa a resposta,
    atualizando as variáveis globais temp_sens1 e temp_sens2.
    """
    global temp_sens1, temp_sens2
    
    payload = bytes([sensor_id]) # 0x01 ou 0x02
    
    print(f"Mestre: Enviando pedido sensor 0x{sensor_id:02X} para escravo 0x{slave_id:02X}...")
    
    try:
        rs485_bus.send_request(slave_id, function, payload)
        response = rs485_bus.receive_response(3000) # Espera 1s
        
        if response is None:
            print(f"Mestre: Timeout (Sensor {sensor_id}).\n")
            return
            
        if len(response) < 4:
            print(f"Mestre: Resposta curta (Sensor {sensor_id}).\n")
            return

        crc_frame = (response[-1] << 8) | response[-2]
        crc_calc = modbus_crc16(response[:-2])

        if crc_frame != crc_calc:
            print(f"Mestre: CRC inválido (Sensor {sensor_id})!\n")
            return
            
        payload_data = response[2:-2]
        
        if not payload_data:
            print(f"Mestre: Resposta OK, sem payload (Sensor {sensor_id}).\n")
            return

        try:
            payload_str = payload_data.decode('utf-8')
            print(f'Mestre: Recebeu -> "{payload_str}"')
            
            # Tenta extrair os dados ("Sensor 1 - 25.5C")
            parts = payload_str.split(' ')
            if len(parts) == 4 and parts[0] == 'Sensor' and parts[2] == '-':
                sensor_num = int(parts[1])
                temp_val = float(parts[3][:-1]) # Remove o 'C'
                
                if sensor_num == 1:
                    temp_sens1 = temp_val
                    print(f"==> Sensor 1 atualizado: {temp_sens1:.2f} C\n")
                elif sensor_num == 2:
                    temp_sens2 = temp_val
                    print(f"==> Sensor 2 atualizado: {temp_sens2:.2f} C\n")
                else:
                    print(f"Sensor desconhecido: {sensor_num}\n")
            else:
                print("Falha ao extrair dados do payload (formato inesperado).\n")
                
        except UnicodeError:
            print(f"Mestre: Recebeu payload, mas não é texto (Sensor {sensor_id})\n")
            
    except Exception as e:
        print(f"Erro durante comunicação Modbus: {e}\n")


# ====================================================================
# === LOOP PRINCIPAL (FUSÃO)
# ====================================================================

print("==================================")
print("Iniciando Mestre Modbus + Cliente MQTT")
print("==================================")

try:
    # 1. Conectar à rede
    conectar_wifi()
    
    # 2. Conectar ao Broker MQTT
    # A variável 'client' é preenchida aqui
    client = conectar_mqtt()
    
    # 3. Inicializar o barramento RS485
    print("Inicializando barramento RS485...")
    rs485_bus = RS485_Master(
        uart_id=UART_ID,
        tx_pin=machine.Pin(UART_TX_PIN),
        rx_pin=machine.Pin(UART_RX_PIN),
        de_re_pin=DE_RE_PIN,
        baud_rate=BAUD_RATE
    )
    print("Barramento RS485 inicializado.")

    # 4. Loop principal de leitura e publicação
    while True:
        print("\n--- Novo Ciclo ---")
        
        # --- ETAPA MODBUS (de blink.py) ---
        # 1) Requisita Sensor 1 (ID 0x01)
        request_sensor(
            rs485_bus=rs485_bus,
            sensor_id=0x01,
            slave_id=SLAVE_ADDRESS,
            function=FUNC_TEXT
        )
        
        # Pequena pausa para o escravo processar
        time.sleep_ms(2000) 

        # 2) Requisita Sensor 2 (ID 0x02)
        request_sensor(
            rs485_bus=rs485_bus,
            sensor_id=0x02,
            slave_id=SLAVE_ADDRESS,
            function=FUNC_TEXT
        )

        # --- ETAPA MQTT (de blink2.py) ---
        
        # 3) Formata a mensagem com os dados lidos
        # Usamos ujson para criar um payload estruturado
        mensagem_payload = ujson.dumps({
            "sensor_1_temp": temp_sens1,
            "sensor_2_temp": temp_sens2,
            "timestamp": time.time()
        })
        
        # 4) Publica a mensagem no broker
        publicar_mensagem(client, MQTT_TOPIC, mensagem_payload)
        
        # 5) Aguarda o intervalo principal
        print(f"--- Ciclo concluído. Aguardando {MODBUS_POLL_INTERVAL_S} segundos ---")
        time.sleep(MODBUS_POLL_INTERVAL_S) 

except Exception as e:
    print(f"Erro inesperado no loop principal: {e}")
    reiniciar_pico()