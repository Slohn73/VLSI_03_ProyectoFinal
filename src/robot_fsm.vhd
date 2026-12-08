-- ============================================================================
-- robot_fsm.vhd  -  Version 4.3 (quinto LDR + ultrasonicos diagonales)
-- Robot movil seguidor de luz con evasion de obstaculos - DE10-Lite
--
-- Interfaz IDENTICA a la version 3: no hay que regenerar el simbolo .bsf
-- ni recablear robot_system.bdf. Los 12 estados y sus codigos (00..11) se
-- conservan, por lo que display_control no cambia.
--
-- Cambios principales respecto a V3 (detalle en docs/REVISION_V4.md):
--  1. Clasificacion por canal: valido / demasiado cerca (d=0, BLOQUEA) /
--     lejos confirmado (no_echo en 2 barridos) / desconocido.
--  2. Giro en el lugar con a lo sumo 1 canal desconocido y ningun canal
--     conocido < D_TURN_MIN (V3 exigia los 4 canales conocidos >= 8 cm).
--  3. Avance: solo exige el frente conocido y > D_STOP. Un lateral cercano
--     (< D_SIDE_MIN) no detiene: obliga a separarse de la pared.
--  4. Busqueda sin luz: giro limitado y despues exploracion hacia adelante;
--     la falta de luz no consume reintentos ni lleva a STOP.
--  5. Si no puede girar ni retroceder pero el frente esta libre, avanza
--     (CLEAR_EDGE) en lugar de quedar en STOP.
--  6. Lado de rodeo persistente; el LDR lateral encendido tiene prioridad;
--     RECOVERY cambia de lado; en una esquina con la pared ya abierta se
--     gira hacia ella (rodear el extremo).
--  7. TURN se repite en el mismo sentido mientras el frente siga bloqueado.
--  8. Tras un atasco se rodea (TURN->FOLLOW_WALL->CLEAR_EDGE) antes de volver
--     a la luz; el rodeo minimo crece con cada episodio sin progreso.
--  9. V4.2: la meta la decide UNICAMENTE el quinto LDR (goal_detected, poco
--     sensible). Con el frente bloqueado y luz al frente, CHECK_GOAL se acerca
--     despacio hasta D_GOAL_MIN para darle oportunidad de encenderse; si no
--     enciende, el objeto se esquiva como obstaculo.
-- 13. V4.3: dos ultrasonicos diagonales (FL, FR a 45 grados) cubren el punto
--     ciego entre el frente y los laterales: < D_DIAG_STOP bloquea el avance,
--     < D_DIAG_NEAR obliga a separarse y reduce la velocidad. Watchdog 500 ms.
-- 10. Atasco: solo frente y atras; ~1.9 s sin cambio con avance o giro
--     ordenado; no se reinicia por alternar 02<->01 (correccion V4.1).
-- 11. Histeresis: perder la luz frontal < 1 barrido no interrumpe el avance.
-- ============================================================================
library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity robot_fsm is
    port (clk, reset : in std_logic;
          light_detected : in std_logic_vector(3 downto 0);
          distance_front, distance_left, distance_right, distance_back : in std_logic_vector(8 downto 0);
          dist_valid, no_echo : in std_logic_vector(3 downto 0);
          scan_done, motor_ready, timer_done, timer_busy : in std_logic;
          -- 5o LDR (meta), ya filtrado por light_detector.goal_detected.
          -- Va al final de las entradas para no mover los cables del BDF.
          goal_detected : in std_logic := '0';
          -- Ultrasonicos diagonales (de ultrasonic_controller), al final de las
          -- entradas. bit 0 = FL (frontal-izquierdo), bit 1 = FR (frontal-derecho).
          -- Sin conectar quedan como "desconocidos" y no afectan.
          distance_fl, distance_fr : in std_logic_vector(8 downto 0) := (others=>'1');
          diag_valid, diag_no_echo : in std_logic_vector(1 downto 0) := "00";
          command : out std_logic_vector(2 downto 0);
          speed_left, speed_right : out std_logic_vector(7 downto 0);
          timer_start, timer_cancel : out std_logic;
          timer_duration_ms : out std_logic_vector(15 downto 0);
          state_out : out std_logic_vector(3 downto 0));
end entity;

architecture rtl of robot_fsm is
    ---------------------------------------------------------------------------
    -- Distancias (cm, medidas desde la cara de cada sensor). Calibrar en pista.
    ---------------------------------------------------------------------------
    constant D_STOP      : natural := 18; -- frente: detenerse
    constant D_CLEAR     : natural := 22; -- frente/lateral: espacio libre
    constant D_SIDE_MIN  : natural := 8;  -- lateral cercano: separarse de la pared
    -- Girar en el lugar: una huella cuadrada de 20x20 cm con sensores en las caras
    -- tiene esquinas a 14.1 cm del centro y caras a 10 cm; al girar, una esquina se
    -- acerca hasta 4.1 cm mas que la lectura. 4.1 + 2 cm de margen ~ 6 cm.
    -- RECALCULAR con la huella real: D_TURN_MIN >= (R_max - R_cara) + 2 cm.
    constant D_TURN_MIN  : natural := 6;
    -- Diagonales (45 grados, ~8 cm del centro). Un objeto que el diagonal mide
    -- a d cm queda, en el peor caso del haz, a ~(5.7 + 0.87*d) cm del eje del
    -- robot: con d = 8 la holgura lateral es de ~1-2 cm (roce inminente).
    -- Con la pared a 10-14 cm al costado el diagonal mide ~17-23 cm, asi que
    -- el seguimiento de pared no los dispara. Calibrar con la huella real.
    constant D_DIAG_STOP  : natural := 8;  -- diagonal: roce inminente, detenerse
    constant D_DIAG_CLEAR : natural := 10; -- diagonal: minimo para dar el frente por libre
    constant D_DIAG_NEAR  : natural := 12; -- diagonal: separarse y reducir velocidad
    constant D_BACK_STOP : natural := 12; -- atras: minimo para el retroceso corto (400 ms)
    constant D_WALL_LOW  : natural := 10; -- banda de seguimiento de pared
    constant D_WALL_HIGH : natural := 14;
    constant D_WALL_END  : natural := 22; -- lateral >= esto: extremo
    constant D_SLOW      : natural := 30; -- frente <= esto: limitar PWM
    constant D_GOAL_MIN  : natural := 8;  -- acercamiento al foco: no pasar de aqui

    ---------------------------------------------------------------------------
    -- Tiempos. Un barrido de 4 sensores dura ~240 ms.
    ---------------------------------------------------------------------------
    constant TURN_MS   : natural := 400;  -- pulso de giro (no es un angulo fijo)
    constant REVERSE_MS: natural := 400;  -- retroceso de escape
    constant EDGE_MS   : natural := 600;  -- avance para rebasar un extremo
    constant INIT_SCANS        : natural := 2;
    constant SELECT_SCANS      : natural := 2;   -- lecturas frescas tras detenerse
    constant SELECT_WAIT_MAX   : natural := 6;   -- sin opcion segura -> STOP
    constant MAX_TURNS         : natural := 8;   -- pulsos de giro por episodio
    constant SEARCH_SPIN_SCANS : natural := 16;  -- ~3.8 s girando sin hallar luz
    constant EXPLORE_LEN       : natural := 10;  -- ~2.4 s avanzando para explorar
    constant REACQ_SPIN_SCANS  : natural := 12;  -- ~2.9 s girando tras rodear
    constant MAX_EVASION_SCANS : natural := 100; -- ~24 s por episodio de evasion
    constant STALL_SCANS       : natural := 6;   -- ~1.4 s sin cambio (+2 de arranque) -> atasco
    constant STALL_DELTA_CM    : natural := 3;
    constant PROGRESS_LEN    : natural := 12;  -- ~2.9 s de avance sostenido hacia la luz
    constant PROGRESS_NEEDED   : natural := 3;   -- con al menos 3 cambios >=3 cm
    constant MAX_EVADES        : natural := 8;   -- episodios sin progreso -> cambiar lado
    constant WALL_MIN_BASE     : natural := 4;   -- barridos minimos en FOLLOW_WALL ...
    constant WALL_MIN_STEP     : natural := 4;   -- ... + este valor por episodio sin progreso
    constant MAX_RETRIES       : natural := 3;
    constant STOP_WAIT_SCANS   : natural := 6;   -- ~1.44 s de pausa en STOP
    constant MAX_AUTO_RESTARTS : natural := 3;
    constant GOAL_SCANS        : natural := 4;   -- ~1 s de confirmacion detenido
    constant APPROACH_SCANS    : natural := 12;  -- ~2.9 s maximo de acercamiento al foco
    constant WATCHDOG_CYCLES   : positive := 25000000; -- 500 ms sin scan_done (barrido de 6 sensores)

    -- Pulso largo completo (>400 cm) repetido en 2 barridos = "lejos".
    -- Sin flanco de ECHO / ECHO alto al iniciar nunca dan permiso.
    constant ALLOW_CONFIRMED_FAR : boolean := true;

    ---------------------------------------------------------------------------
    -- Meta: UNICAMENTE el quinto LDR (goal_detected). Se calibra poco sensible
    -- para que solo encienda con el foco muy cerca. Se confirma GOAL_SCANS
    -- barridos seguidos con el robot detenido.
    ---------------------------------------------------------------------------
    constant ENABLE_GOAL : boolean := true;

    ---------------------------------------------------------------------------
    -- Comandos y velocidades (PWM de 8 bits)
    ---------------------------------------------------------------------------
    constant CMD_STOP     : std_logic_vector(2 downto 0) := "000";
    constant CMD_FORWARD  : std_logic_vector(2 downto 0) := "001";
    constant CMD_BACKWARD : std_logic_vector(2 downto 0) := "010";
    constant CMD_LEFT     : std_logic_vector(2 downto 0) := "011";
    constant CMD_RIGHT    : std_logic_vector(2 downto 0) := "100";
    constant V_FORWARD : natural := 140; -- 55 %
    constant V_EVADE   : natural := 128; -- 50 %
    constant V_SEARCH  : natural := 115; -- 45 %
    constant V_SLOW    : natural := 102; -- 40 %
    constant V_FAST    : natural := 140; -- 55 %
    constant V_FAR     : natural := 115; -- 45 % tope con lecturas dudosas
    constant V_APPROACH: natural := 115; -- 45 % acercamiento al foco en CHECK_GOAL

    type state_t is (INIT, SEARCH_LIGHT, FOLLOW_LIGHT, CHECK_GOAL,
        SELECT_DIRECTION, TURN, FOLLOW_WALL, CLEAR_EDGE, REACQUIRE_LIGHT,
        RECOVERY, GOAL, STOP);
    signal state, ns : state_t := INIT;

    -- Canales: 0 frente, 1 izq, 2 der, 3 atras, 4 FL (diag. izq), 5 FR (diag. der)
    type dist_array is array(0 to 5) of natural range 0 to 511;
    signal d, eff : dist_array := (others=>511);
    signal dv6, ne6 : std_logic_vector(5 downto 0);
    signal valid, close0, far_ok, known : std_logic_vector(5 downto 0);
    signal far_prev, far_confirm : std_logic_vector(5 downto 0) := (others=>'0');
    signal diag_block, front_blocked_f, diag_near_l, diag_near_r, diag_clear : boolean;
    -- Lado del ultimo bloqueo por diagonal: girar al lado contrario y rodear.
    signal diag_hit_l, diag_hit_r : std_logic := '0';
    signal unk_count : natural range 0 to 4;

    signal front_blocked, front_safe, front_clear, back_safe, turn_safe : boolean;
    signal left_near, right_near, left_clear, right_clear : boolean;
    signal goal_now : boolean;
    signal space_l, space_r : natural range 0 to 511;

    signal age : natural range 0 to WATCHDOG_CYCLES := WATCHDOG_CYCLES;
    signal state_scans, evasion_scans : natural range 0 to 127 := 0;
    signal wait_scans : natural range 0 to 7 := 0;
    signal settled_scans : natural range 0 to 3 := 0;
    signal armed, turn_finished : std_logic := '0';
    signal turn_count : natural range 0 to 15 := 0;
    signal wall_right, side_locked : std_logic := '0';
    signal wall_cm : natural range 0 to 511;
    signal wall_known, wall_valid : boolean;
    signal wall_seen : std_logic := '0';
    signal edge_count, wall_unk : natural range 0 to 3 := 0;
    signal search_spin : natural range 0 to 63 := 0;
    signal explore : std_logic := '0';
    signal explore_cnt : natural range 0 to 15 := 0;
    signal retries : natural range 0 to MAX_RETRIES := 0;
    signal auto_restarts : natural range 0 to MAX_AUTO_RESTARTS := 0;
    signal stop_safe_scans : natural range 0 to 2 := 0;
    signal evade_count : natural range 0 to MAX_EVADES := 0;
    signal progress_cnt : natural range 0 to PROGRESS_NEEDED := 0;
    signal progress_scans : natural range 0 to PROGRESS_LEN := 0;
    signal stall_escape : std_logic := '0'; -- rodeo obligatorio tras un atasco
    signal wall_min : natural range 0 to 63;
    signal stall_hit : boolean;
    signal lost_scans : natural range 0 to 3 := 0; -- histeresis de perdida de luz frontal
    signal goal_count : natural range 0 to 15 := 0;
    -- '1' tras un acercamiento sin 5o LDR: ese objeto no es el foco; no volver a
    -- acercarse hasta rodearlo (REACQUIRE) o avanzar ~3 s hacia la luz.
    signal not_goal : std_logic := '0';
    -- Detector de atasco (eje longitudinal: frente y atras)
    signal anchor_f, anchor_b : natural range 0 to 511 := 511;
    signal anchor_fv, anchor_bv : std_logic := '0';
    signal anchor_set, moving_entire_scan : std_logic := '0';
    signal stall_count : natural range 0 to STALL_SCANS := 0;

    signal c : std_logic_vector(2 downto 0);
    signal vl, vr : natural range 0 to 255;
    signal retrig, start_int : std_logic;

    function evasive(s : state_t) return boolean is
    begin
        return s=SELECT_DIRECTION or s=TURN or s=FOLLOW_WALL or
               s=CLEAR_EDGE or s=REACQUIRE_LIGHT;
    end function;
    -- Estados con movimiento hacia adelante o giro de busqueda: el detector de
    -- atasco NO se reinicia al pasar entre ellos (p. ej. 02 <-> 01 por parpadeo).
    function stall_group(s : state_t) return boolean is
    begin
        return s=FOLLOW_LIGHT or s=SEARCH_LIGHT or s=REACQUIRE_LIGHT or s=FOLLOW_WALL;
    end function;
    function is_spin(v : std_logic_vector(2 downto 0)) return boolean is
    begin
        return v=CMD_LEFT or v=CMD_RIGHT;
    end function;
begin
    ---------------------------------------------------------------------------
    -- Clasificacion de cada canal ultrasonico
    ---------------------------------------------------------------------------
    d(0)<=to_integer(unsigned(distance_front)); d(1)<=to_integer(unsigned(distance_left));
    d(2)<=to_integer(unsigned(distance_right)); d(3)<=to_integer(unsigned(distance_back));
    d(4)<=to_integer(unsigned(distance_fl));    d(5)<=to_integer(unsigned(distance_fr));
    dv6 <= diag_valid & dist_valid;  ne6 <= diag_no_echo & no_echo;
    GEN_CLASS: for i in 0 to 5 generate
        valid(i)  <= '1' when dv6(i)='1' and d(i)>=2 and d(i)<=400 else '0';
        -- hc_sr04_reader entrega d=0, valid=0, no_echo=0 cuando el pulso
        -- completo equivale a < 2 cm: es un objeto pegado, no un fallo.
        close0(i) <= '1' when dv6(i)='0' and ne6(i)='0' and d(i)=0 else '0';
        far_ok(i) <= '1' when ALLOW_CONFIRMED_FAR and ne6(i)='1' and
                              far_confirm(i)='1' and d(i)=511 else '0';
        known(i)  <= valid(i) or close0(i) or far_ok(i);
        eff(i)    <= d(i) when valid(i)='1' else 0 when close0(i)='1' else 511;
    end generate;

    process(all)
        variable n : natural range 0 to 4;
    begin
        n := 0;
        for i in 0 to 3 loop
            if known(i)='0' then n := n+1; end if;
        end loop;
        unk_count <= n;
    end process;

    -- Diagonales: solo cuentan con lectura conocida (sin eco no bloquea).
    diag_block  <= (known(4)='1' and eff(4)<D_DIAG_STOP) or (known(5)='1' and eff(5)<D_DIAG_STOP);
    diag_near_l <= known(4)='1' and eff(4)<D_DIAG_NEAR;
    diag_near_r <= known(5)='1' and eff(5)<D_DIAG_NEAR;
    diag_clear  <= not ((known(4)='1' and eff(4)<D_DIAG_CLEAR) or (known(5)='1' and eff(5)<D_DIAG_CLEAR));
    front_blocked_f <= known(0)='1' and eff(0)<=D_STOP;   -- solo el sensor frontal
    front_blocked   <= front_blocked_f or diag_block;
    left_near  <= known(1)='1' and eff(1)<D_SIDE_MIN;
    right_near <= known(2)='1' and eff(2)<D_SIDE_MIN;
    -- Avanzar o retroceder: solo exige el canal del eje de movimiento. Un lateral
    -- cercano no detiene el avance: obliga a separarse de la pared (ver steer).
    front_safe  <= known(0)='1' and eff(0)>D_STOP and not diag_block;
    front_clear <= front_safe and eff(0)>=D_CLEAR and diag_clear;
    back_safe   <= known(3)='1' and eff(3)>D_BACK_STOP;
    -- Girar en el lugar (chasis circular): ningun canal conocido demasiado
    -- cerca y a lo sumo un canal desconocido.
    turn_safe <= unk_count<=1 and
        not (known(0)='1' and eff(0)<D_TURN_MIN) and not (known(1)='1' and eff(1)<D_TURN_MIN) and
        not (known(2)='1' and eff(2)<D_TURN_MIN) and not (known(3)='1' and eff(3)<D_TURN_MIN) and
        not (known(4)='1' and eff(4)<D_TURN_MIN) and not (known(5)='1' and eff(5)<D_TURN_MIN);
    left_clear  <= known(1)='1' and eff(1)>=D_CLEAR;
    right_clear <= known(2)='1' and eff(2)>=D_CLEAR;
    space_l <= eff(1) when known(1)='1' else 0;
    space_r <= eff(2) when known(2)='1' else 0;

    goal_now <= ENABLE_GOAL and goal_detected='1';

    wall_cm    <= eff(2) when wall_right='1' else eff(1);
    wall_known <= known(2)='1' when wall_right='1' else known(1)='1';
    wall_valid <= valid(2)='1' when wall_right='1' else valid(1)='1';
    wall_min   <= WALL_MIN_BASE + WALL_MIN_STEP*evade_count;
    stall_hit  <= stall_count>=STALL_SCANS;

    ---------------------------------------------------------------------------
    -- Salidas hacia los otros bloques
    ---------------------------------------------------------------------------
    command <= c;
    speed_left  <= std_logic_vector(to_unsigned(vl,8));
    speed_right <= std_logic_vector(to_unsigned(vr,8));
    state_out <= std_logic_vector(to_unsigned(state_t'pos(state),4));
    timer_duration_ms <= std_logic_vector(to_unsigned(TURN_MS,16))    when state=TURN else
                         std_logic_vector(to_unsigned(REVERSE_MS,16)) when state=RECOVERY else
                         std_logic_vector(to_unsigned(EDGE_MS,16))    when state=CLEAR_EDGE else
                         (others=>'0');
    -- El temporizador arranca solo cuando motor_control confirma la orden.
    start_int <= '1' when (state=TURN or state=RECOVERY or state=CLEAR_EDGE) and
                 turn_finished='0' and armed='0' and timer_busy='0' and
                 motor_ready='1' and c/=CMD_STOP and ns=state and reset='0' else '0';
    timer_start  <= start_int;
    timer_cancel <= '1' when ns/=state or retrig='1' or reset='1' else '0';

    ---------------------------------------------------------------------------
    -- Logica combinacional: siguiente estado, comando y velocidades
    ---------------------------------------------------------------------------
    process(all)
        variable nxt : state_t;
        variable cmd : std_logic_vector(2 downto 0);
        variable l, r : natural range 0 to 255;
        variable rt : std_logic;
        variable cap : boolean;
        -- Separarse de un lateral o diagonal cercano tiene prioridad sobre
        -- cualquier otra correccion.
        procedure steer_away is
            variable nl, nr : boolean;
        begin
            nl := left_near or diag_near_l; nr := right_near or diag_near_r;
            if nl and not nr then l := V_FAST; r := V_SLOW;
            elsif nr and not nl then l := V_SLOW; r := V_FAST;
            elsif nl and nr then l := V_SLOW; r := V_SLOW;
            end if;
        end procedure;
    begin
        nxt := state; cmd := CMD_STOP; l := 0; r := 0; rt := '0';
        case state is
            when INIT =>
                if age<WATCHDOG_CYCLES and state_scans>=INIT_SCANS then nxt := SEARCH_LIGHT; end if;

            when SEARCH_LIGHT | REACQUIRE_LIGHT =>
                if light_detected(0)='1' then
                    if front_clear then nxt := FOLLOW_LIGHT;
                    elsif front_blocked then
                        -- luz al frente y algo cerca: puede ser el foco
                        if not_goal='0' and front_blocked_f and not diag_block then nxt := CHECK_GOAL;
                        else nxt := SELECT_DIRECTION; end if;
                    elsif wait_scans>=2 then nxt := SELECT_DIRECTION;
                    end if;
                elsif state=REACQUIRE_LIGHT and search_spin>=REACQ_SPIN_SCANS then
                    nxt := SEARCH_LIGHT;
                elsif explore='1' then
                    -- Exploracion: avanzar un tramo para cambiar de punto de vista.
                    if front_clear then cmd := CMD_FORWARD; l := V_SEARCH; r := V_SEARCH; steer_away;
                    elsif front_blocked or wait_scans>=2 then nxt := SELECT_DIRECTION;
                    end if;
                elsif turn_safe then
                    if light_detected(1)='1' and light_detected(2)='0' then cmd := CMD_LEFT;
                    elsif light_detected(2)='1' and light_detected(1)='0' then cmd := CMD_RIGHT;
                    elsif light_detected(1)='1' then cmd := CMD_LEFT;
                    elsif light_detected(3)='1' then
                        -- Luz atras: girar hacia el lado con mas espacio.
                        if space_l>space_r then cmd := CMD_LEFT; else cmd := CMD_RIGHT; end if;
                    elsif state=REACQUIRE_LIGHT then
                        -- Tras rodear, la luz suele quedar del lado del obstaculo.
                        if wall_right='1' then cmd := CMD_RIGHT; else cmd := CMD_LEFT; end if;
                    else cmd := CMD_RIGHT;
                    end if;
                    l := V_SEARCH; r := V_SEARCH;
                elsif wait_scans>=2 then nxt := SELECT_DIRECTION;
                end if;

            when FOLLOW_LIGHT =>
                if front_blocked then
                    -- Luz al frente y algo cerca: puede ser el foco (CHECK_GOAL se
                    -- acerca y lo comprueba con el 5o LDR); si no hay luz, obstaculo.
                    if light_detected(0)='1' and not_goal='0' and front_blocked_f and not diag_block then
                        nxt := CHECK_GOAL;
                    else nxt := SELECT_DIRECTION; end if;
                elsif not front_safe then
                    -- Frente desconocido: detenerse y reevaluar.
                    if wait_scans>=2 then nxt := SELECT_DIRECTION; end if;
                elsif light_detected(0)='0' and lost_scans>=2 then nxt := SEARCH_LIGHT;
                else
                    cmd := CMD_FORWARD; l := V_FORWARD; r := V_FORWARD;
                    -- Corregir hacia el LDR lateral encendido...
                    if light_detected(1)='1' and light_detected(2)='0' then l := V_SLOW;
                    elsif light_detected(2)='1' and light_detected(1)='0' then r := V_SLOW;
                    end if;
                    steer_away; -- ...salvo que un lateral este demasiado cerca.
                end if;

            when CHECK_GOAL =>
                -- 1) 5o LDR encendido: detenido, confirmar GOAL_SCANS barridos.
                -- 2) Si no: acercarse despacio en linea recta hasta D_GOAL_MIN
                --    (maximo APPROACH_SCANS). Si no enciende, es un obstaculo
                --    iluminado: se esquiva (SELECT_DIRECTION) o se busca la luz.
                if goal_now then
                    if goal_count>=GOAL_SCANS then nxt := GOAL; end if;
                elsif scan_done='1' and light_detected(0)='0' then
                    if front_blocked then nxt := SELECT_DIRECTION; else nxt := SEARCH_LIGHT; end if;
                elsif state_scans>=APPROACH_SCANS or (wait_scans>=2 and goal_count=0) then
                    if front_blocked then nxt := SELECT_DIRECTION; else nxt := SEARCH_LIGHT; end if;
                elsif valid(0)='1' and d(0)>D_GOAL_MIN and not diag_block then
                    cmd := CMD_FORWARD; l := V_APPROACH; r := V_APPROACH;
                end if;

            when SELECT_DIRECTION =>
                if state_scans>=SELECT_SCANS then
                    if light_detected(0)='1' and front_clear and stall_escape='0' then nxt := FOLLOW_LIGHT;
                    elsif turn_safe then nxt := TURN;
                    elsif front_clear then nxt := CLEAR_EDGE; -- no puede girar: salir hacia adelante
                    elsif back_safe then nxt := RECOVERY;
                    elsif state_scans>=SELECT_WAIT_MAX then nxt := STOP;
                    end if;
                end if;

            when TURN =>
                if turn_finished='1' then
                    if settled_scans>=2 then
                        if front_clear then
                            if light_detected(0)='1' and stall_escape='0' then nxt := FOLLOW_LIGHT;
                            else nxt := FOLLOW_WALL; end if;
                        elsif turn_safe and turn_count<MAX_TURNS-1 then rt := '1';
                        else nxt := RECOVERY;
                        end if;
                    end if;
                elsif timer_done='1' then null;
                elsif not turn_safe then nxt := SELECT_DIRECTION;
                else
                    if wall_right='1' then cmd := CMD_LEFT; else cmd := CMD_RIGHT; end if;
                    l := V_EVADE; r := V_EVADE;
                end if;

            when FOLLOW_WALL =>
                if front_blocked then
                    -- Esquina: si el lado de la pared ya esta abierto se gira hacia el
                    -- (rodear el extremo); si no, se sigue girando hacia el lado libre.
                    if turn_safe then nxt := TURN; else nxt := SELECT_DIRECTION; end if;
                elsif not front_safe then
                    if wait_scans>=2 then nxt := SELECT_DIRECTION; end if;
                elsif light_detected(0)='1' and front_clear and state_scans>=wall_min and
                      stall_escape='0' then
                    nxt := FOLLOW_LIGHT;
                elsif state_scans>=wall_min and stall_escape='0' and
                      ((wall_right='1' and light_detected(1)='1') or
                       (wall_right='0' and light_detected(2)='1')) then
                    nxt := REACQUIRE_LIGHT; -- la luz esta del lado libre
                elsif edge_count>=2 and (wall_seen='1' or state_scans>=4) and
                      (stall_escape='0' or state_scans>=wall_min) then
                    nxt := CLEAR_EDGE; -- tras un atasco el rodeo dura al menos wall_min
                else
                    cmd := CMD_FORWARD; l := V_EVADE; r := V_EVADE;
                    if wall_valid and wall_cm<D_WALL_LOW then
                        if wall_right='1' then l := V_SLOW; r := V_FAST; else l := V_FAST; r := V_SLOW; end if;
                    elsif wall_valid and wall_cm>D_WALL_HIGH and wall_cm<D_WALL_END then
                        if wall_right='1' then l := V_FAST; r := V_SLOW; else l := V_SLOW; r := V_FAST; end if;
                    end if;
                    steer_away;
                end if;

            when CLEAR_EDGE =>
                if timer_done='1' then nxt := REACQUIRE_LIGHT;
                elsif front_blocked then nxt := SELECT_DIRECTION;
                elsif front_safe then cmd := CMD_FORWARD; l := V_EVADE; r := V_EVADE; steer_away;
                elsif wait_scans>=2 then nxt := SELECT_DIRECTION;
                end if;

            when RECOVERY =>
                if timer_done='1' then nxt := SELECT_DIRECTION;
                elsif back_safe then cmd := CMD_BACKWARD; l := V_EVADE; r := V_EVADE;
                elsif armed='0' and state_scans>=2 then
                    if turn_safe then nxt := SELECT_DIRECTION; else nxt := STOP; end if;
                end if;

            when GOAL => null; -- meta confirmada: requiere reset del usuario.

            when STOP =>
                if age<WATCHDOG_CYCLES and state_scans>=STOP_WAIT_SCANS and
                   stop_safe_scans>=2 and auto_restarts<MAX_AUTO_RESTARTS then
                    if light_detected(0)='1' and front_clear then nxt := FOLLOW_LIGHT;
                    elsif turn_safe or front_clear then nxt := SEARCH_LIGHT;
                    elsif back_safe then nxt := RECOVERY;
                    end if;
                end if;
        end case;

        -- Supervisores globales
        if evasive(state) and evasion_scans>=MAX_EVASION_SCANS then nxt := RECOVERY; end if;
        if stall_hit then nxt := RECOVERY; end if;
        -- 5o LDR encendido en cualquier estado de movimiento: verificar meta
        -- (tiene prioridad sobre el atasco: puede estar tocando el foco).
        if goal_now and (state=SEARCH_LIGHT or state=FOLLOW_LIGHT or state=REACQUIRE_LIGHT or
                         state=FOLLOW_WALL or state=CLEAR_EDGE) then
            nxt := CHECK_GOAL;
        end if;
        if nxt=RECOVERY and state/=RECOVERY and state/=STOP and retries>=MAX_RETRIES then nxt := STOP; end if;
        if state/=INIT and state/=GOAL and state/=STOP and age=WATCHDOG_CYCLES then nxt := STOP; end if;

        -- Limitar velocidad con lecturas dudosas o cerca de un objeto.
        if cmd=CMD_FORWARD then
            cap := valid(0)='0' or valid(1)='0' or valid(2)='0' or eff(0)<=D_SLOW or diag_near_l or diag_near_r;
        elsif cmd/=CMD_STOP then
            cap := valid(3 downto 0)/="1111";
        else
            cap := false;
        end if;
        if cap and (l>V_FAR or r>V_FAR) then
            if l>r then
                if r>=l-V_FAR+V_SLOW then r := r-(l-V_FAR); else r := V_SLOW; end if;
                l := V_FAR;
            elsif r>l then
                if l>=r-V_FAR+V_SLOW then l := l-(r-V_FAR); else l := V_SLOW; end if;
                r := V_FAR;
            else l := V_FAR; r := V_FAR;
            end if;
        end if;

        if reset='1' then nxt := INIT; rt := '0'; end if;
        if nxt/=state or rt='1' or reset='1' then cmd := CMD_STOP; l := 0; r := 0; end if;
        ns <= nxt; c <= cmd; vl <= l; vr <= r; retrig <= rt;
    end process;

    ---------------------------------------------------------------------------
    -- Registros
    ---------------------------------------------------------------------------
    process(clk)
        variable comparable, changed : boolean;
        variable flip : boolean;
    begin
        if rising_edge(clk) then
            if reset='1' then
                state<=INIT; age<=WATCHDOG_CYCLES; state_scans<=0; evasion_scans<=0;
                wait_scans<=0; settled_scans<=0; armed<='0'; turn_finished<='0';
                turn_count<=0; wall_right<='1'; side_locked<='0'; wall_seen<='0';
                edge_count<=0; wall_unk<=0; search_spin<=0; explore<='0'; explore_cnt<=0;
                retries<=0; auto_restarts<=0; stop_safe_scans<=0; evade_count<=0;
                progress_cnt<=0; progress_scans<=0; stall_escape<='0'; goal_count<=0; not_goal<='0';
                diag_hit_l<='0'; diag_hit_r<='0';
                lost_scans<=0;
                far_prev<=(others=>'0'); far_confirm<=(others=>'0');
                anchor_f<=511; anchor_b<=511; anchor_fv<='0'; anchor_bv<='0';
                anchor_set<='0'; moving_entire_scan<='0'; stall_count<=0;
            else
                state <= ns;
                flip := false;

                -- Watchdog del barrido ultrasonico
                if scan_done='1' then age<=0;
                elsif age<WATCHDOG_CYCLES then age<=age+1; end if;

                -- "Lejos" solo con dos pulsos largos en barridos consecutivos.
                for i in 0 to 5 loop
                    if ne6(i)/='1' then far_confirm(i)<='0'; end if;
                    if scan_done='1' then
                        far_prev(i)<=ne6(i);
                        far_confirm(i)<=ne6(i) and far_prev(i);
                    end if;
                end loop;

                -- Contadores por estado
                if ns/=state then state_scans<=0; wait_scans<=0;
                elsif scan_done='1' then
                    if state_scans<127 then state_scans<=state_scans+1; end if;
                    if c=CMD_STOP then
                        if wait_scans<7 then wait_scans<=wait_scans+1; end if;
                    else wait_scans<=0; end if;
                end if;
                if not evasive(state) then evasion_scans<=0;
                elsif scan_done='1' and evasion_scans<127 then evasion_scans<=evasion_scans+1; end if;

                -- Temporizador de maniobra y repeticion de giro
                if ns/=state or retrig='1' then armed<='0'; turn_finished<='0';
                else
                    if start_int='1' then armed<='1'; end if;
                    if state=TURN and timer_done='1' then turn_finished<='1'; end if;
                end if;
                if ns=TURN and state/=TURN then turn_count<=0;
                elsif retrig='1' and turn_count<15 then turn_count<=turn_count+1; end if;
                if ns/=state or retrig='1' or (state=TURN and timer_done='1') then settled_scans<=0;
                elsif state=TURN and turn_finished='1' and scan_done='1' and settled_scans<3 then
                    settled_scans<=settled_scans+1;
                end if;

                -- Lado de rodeo (wall_right='1': obstaculo a la derecha, girar a la izquierda)
                -- Prioridad: lado con LDR encendido y libre; si no, lado bloqueado del
                -- episodio; si no hay bloqueo, el lado con mas espacio.
                if state=SELECT_DIRECTION and ns=TURN and (diag_hit_l='1' or diag_hit_r='1') then
                    -- Bloqueo por diagonal: girar al lado contrario al obstaculo.
                    if diag_hit_l='1' then wall_right<='0'; else wall_right<='1'; end if;
                    side_locked<='1';
                elsif state=SELECT_DIRECTION and ns=TURN then
                    if light_detected(1)='1' and light_detected(2)='0' and left_clear then wall_right<='1';
                    elsif light_detected(2)='1' and light_detected(1)='0' and right_clear then wall_right<='0';
                    elsif side_locked='0' then
                        if space_l>=space_r then wall_right<='1'; else wall_right<='0'; end if;
                    end if;
                    side_locked<='1';
                end if;
                if state=FOLLOW_WALL and ns=TURN and wall_known and wall_cm>=D_WALL_END then
                    flip := true;
                end if;
                -- Nuevo bloqueo o atasco mientras se aproxima: contar episodios sin progreso.
                if (ns=SELECT_DIRECTION and (state=FOLLOW_LIGHT or state=SEARCH_LIGHT or state=REACQUIRE_LIGHT))
                   or (stall_hit and state/=RECOVERY) then
                    if evade_count>=MAX_EVADES-1 then evade_count<=0; flip := true;
                    else evade_count<=evade_count+1; end if;
                end if;
                -- RECOVERY: el intento fallo; probar por el otro lado (salvo que el
                -- lado lo haya decidido un diagonal).
                if ns=RECOVERY and state/=RECOVERY and side_locked='1' and
                   diag_hit_l='0' and diag_hit_r='0' then flip := true; end if;
                if flip then wall_right<=not wall_right; end if;

                -- Seguimiento de pared: deteccion de extremo
                if state/=FOLLOW_WALL or ns/=state then wall_seen<='0'; edge_count<=0; wall_unk<=0;
                elsif scan_done='1' then
                    if wall_known and wall_cm<D_WALL_END then
                        wall_seen<='1'; edge_count<=0; wall_unk<=0;
                    elsif wall_known then
                        if edge_count<3 then edge_count<=edge_count+1; end if; wall_unk<=0;
                    else
                        -- Lateral sin eco util (esquina inclinada): tras 3 barridos se trata como extremo.
                        if wall_unk<3 then wall_unk<=wall_unk+1; end if;
                        if wall_unk>=2 then edge_count<=2; end if;
                    end if;
                end if;

                -- Busqueda: giro limitado y exploracion
                if not (state=SEARCH_LIGHT or state=REACQUIRE_LIGHT) or ns/=state then
                    search_spin<=0; explore<='0'; explore_cnt<=0;
                elsif scan_done='1' then
                    if explore='1' then
                        if explore_cnt>=EXPLORE_LEN-1 then explore<='0'; explore_cnt<=0;
                        else explore_cnt<=explore_cnt+1; end if;
                    elsif is_spin(c) then
                        if state=SEARCH_LIGHT and search_spin>=SEARCH_SPIN_SCANS-1 then
                            explore<='1'; explore_cnt<=0; search_spin<=0;
                        elsif search_spin<63 then search_spin<=search_spin+1;
                        end if;
                    end if;
                end if;

                -- Acercamiento al foco sin 5o LDR: recordar que no era el foco.
                if state=CHECK_GOAL and ns/=CHECK_GOAL and ns/=GOAL then not_goal<='1';
                elsif ns=REACQUIRE_LIGHT and state/=REACQUIRE_LIGHT then not_goal<='0';
                end if;

                -- Bloqueo por diagonal (el frontal no ve el objeto): recordar el lado y
                -- obligar a rodear antes de volver a la luz, como tras un atasco.
                if ns=SELECT_DIRECTION and state/=SELECT_DIRECTION and diag_block and not front_blocked_f then
                    if known(4)='1' and eff(4)<D_DIAG_STOP then diag_hit_l<='1'; diag_hit_r<='0';
                    else diag_hit_l<='0'; diag_hit_r<='1'; end if;
                elsif ns=TURN and state=SELECT_DIRECTION then
                    diag_hit_l<='0'; diag_hit_r<='0';
                end if;

                -- Escape de atasco: obliga a rodear antes de volver a la luz.
                if stall_hit or (evasive(state) and evasion_scans>=MAX_EVASION_SCANS) or
                   (ns=SELECT_DIRECTION and state/=SELECT_DIRECTION and diag_block and not front_blocked_f) then
                    stall_escape<='1';
                elsif ns=REACQUIRE_LIGHT and state/=REACQUIRE_LIGHT then
                    stall_escape<='0';   -- rodeo completado
                end if;

                -- Reintentos y reinicios automaticos
                if state=STOP and ns/=STOP then
                    auto_restarts<=auto_restarts+1; retries<=0; evade_count<=0; side_locked<='0';
                    stall_escape<='0'; not_goal<='0'; diag_hit_l<='0'; diag_hit_r<='0';
                    if ns=RECOVERY then retries<=1; end if;
                elsif ns=RECOVERY and state/=RECOVERY and retries<MAX_RETRIES then
                    retries<=retries+1;
                end if;
                if state/=STOP or ns/=STOP or age=WATCHDOG_CYCLES then stop_safe_scans<=0;
                elsif scan_done='1' then
                    if front_clear or turn_safe or back_safe then
                        if stop_safe_scans<2 then stop_safe_scans<=stop_safe_scans+1; end if;
                    else stop_safe_scans<=0; end if;
                end if;

                if state/=FOLLOW_LIGHT or ns/=state or light_detected(0)='1' then lost_scans<=0;
                elsif scan_done='1' and lost_scans<3 then lost_scans<=lost_scans+1; end if;

                -- Meta
                if state/=CHECK_GOAL or ns/=CHECK_GOAL then goal_count<=0;
                elsif scan_done='1' then
                    if goal_now then
                        if goal_count<15 then goal_count<=goal_count+1; end if;
                    else goal_count<=0; end if;   -- confirmacion consecutiva
                end if;

                -- Atasco: movimiento ordenado (avance o giro) sin cambio en frente
                -- ni atras. Se mantiene al pasar entre estados del grupo (02/01/08/06)
                -- y se reinicia al salir del grupo (TURN, RECOVERY, STOP, ...).
                if not (stall_group(state) and stall_group(ns)) then
                    moving_entire_scan<='0'; anchor_set<='0'; stall_count<=0;
                elsif scan_done='1' and c/=CMD_STOP and motor_ready='1' then
                    if moving_entire_scan='1' then
                        comparable := (valid(0)='1' and anchor_fv='1') or (valid(3)='1' and anchor_bv='1');
                        changed := (valid(0)='1' and anchor_fv='1' and abs(d(0)-anchor_f)>=STALL_DELTA_CM) or
                                   (valid(3)='1' and anchor_bv='1' and abs(d(3)-anchor_b)>=STALL_DELTA_CM);
                        if anchor_set='0' or not comparable or changed then
                            anchor_f<=d(0); anchor_b<=d(3); anchor_fv<=valid(0); anchor_bv<=valid(3);
                            anchor_set<='1'; stall_count<=0;
                        elsif stall_count<STALL_SCANS then
                            stall_count<=stall_count+1;
                        end if;
                        if changed and anchor_set='1' and state=FOLLOW_LIGHT and
                           progress_cnt<PROGRESS_NEEDED then
                            progress_cnt<=progress_cnt+1;
                        end if;
                    end if;
                    moving_entire_scan<='1';
                end if;
                -- Progreso real: ~3 s seguidos avanzando hacia la luz con cambios de
                -- distancia. Libera presupuestos y el lado de rodeo.
                if state/=FOLLOW_LIGHT or ns/=state then progress_cnt<=0; progress_scans<=0;
                elsif scan_done='1' and c=CMD_FORWARD then
                    if progress_scans>=PROGRESS_LEN-1 and progress_cnt>=PROGRESS_NEEDED then
                        retries<=0; auto_restarts<=0; evade_count<=0; side_locked<='0';
                        stall_escape<='0'; progress_scans<=0; progress_cnt<=0; not_goal<='0';
                    elsif progress_scans<PROGRESS_LEN then progress_scans<=progress_scans+1;
                    end if;
                end if;
            end if;
        end if;
    end process;
end architecture;
