library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
entity robot_fsm is
    port (clk, reset : in std_logic;
          light_detected : in std_logic_vector(3 downto 0);
          distance_front, distance_left, distance_right, distance_back : in std_logic_vector(8 downto 0);
          dist_valid, no_echo : in std_logic_vector(3 downto 0);
          scan_done, motor_ready, timer_done, timer_busy : in std_logic;
          command : out std_logic_vector(2 downto 0);
          speed_left, speed_right : out std_logic_vector(7 downto 0);
          timer_start, timer_cancel : out std_logic;
          timer_duration_ms : out std_logic_vector(15 downto 0);
          state_out : out std_logic_vector(3 downto 0));
end entity;
architecture rtl of robot_fsm is
    -- Distancias medidas desde cada sensor (cm); calibrar en pista.
    constant D_STOP : natural := 18;
    constant D_CLEAR : natural := 22;
    constant D_SIDE_MIN : natural := 8;
    constant D_BACK_STOP : natural := 18;
    constant D_WALL_LOW : natural := 10;
    constant D_WALL_HIGH : natural := 14;
    constant D_WALL_END : natural := 22;
    constant TURN_MS : natural := 500;
    constant REVERSE_MS : natural := 300;
    constant EDGE_MS : natural := 300;
    constant MAX_EVASION_SCANS : natural := 42;
    constant STALL_SCANS : natural := 20; -- ~4.8 s de avance sostenido
    constant STALL_DELTA_CM : natural := 3;
    constant STOP_WAIT_SCANS : natural := 6; -- pausa ~1.44 s
    constant MAX_AUTO_RESTARTS : natural := 3;
    constant GOAL_ARM_SCANS : natural := 3;
    -- Un pulso completo >400 cm repetido no equivale a un sensor desconectado.
    -- Permiso conservador, calibrable; sin flanco / ECHO atascado nunca dan permiso.
    constant ALLOW_CONFIRMED_FAR : boolean := true;
    constant MAX_RETRIES : natural := 3;
    constant WATCHDOG_CYCLES : positive := 17500000; -- 350 ms
    constant GOAL_SCANS : natural := 6; -- ~1.44 s de barridos
    -- Patron calibrable de llegada: frontal + ambos laterales, posterior oscuro.
    -- No mide intensidad absoluta; no supone que el foco refleje ultrasonido.
    -- Deshabilitar durante pruebas de evasion si es necesario.
    constant ENABLE_GOAL : boolean := true;
    constant GOAL_MASK : std_logic_vector(3 downto 0) := "1111";
    constant GOAL_PATTERN : std_logic_vector(3 downto 0) := "0111";
    constant CMD_STOP : std_logic_vector(2 downto 0) := "000";
    constant CMD_FORWARD : std_logic_vector(2 downto 0) := "001";
    constant CMD_BACKWARD : std_logic_vector(2 downto 0) := "010";
    constant CMD_LEFT : std_logic_vector(2 downto 0) := "011";
    constant CMD_RIGHT : std_logic_vector(2 downto 0) := "100";
    constant V_FORWARD : natural := 140; -- 55 %
    constant V_EVADE : natural := 128; -- 50 %
    constant V_SEARCH : natural := 115; -- 45 %
    constant V_SLOW : natural := 102; -- 40 %
    constant V_FAST : natural := 140; -- 55 %
    constant V_FAR : natural := 115; -- 45 % si se usa un pulso fuera de alcance
    constant D_SLOW : natural := 30; -- reducir velocidad al acercarse a un objeto
    -- Los codigos coinciden con la version anterior del display.
    type state_t is (INIT, SEARCH_LIGHT, FOLLOW_LIGHT, CHECK_GOAL,
        SELECT_DIRECTION, TURN, FOLLOW_WALL, CLEAR_EDGE, REACQUIRE_LIGHT,
        RECOVERY, GOAL, STOP);
    signal state : state_t := INIT;
    signal ns : state_t;
    type dist_array is array(0 to 3) of natural range 0 to 511;
    signal d, anchor : dist_array := (others=>511);
    signal valid, anchor_valid : std_logic_vector(3 downto 0) := (others=>'0');
    signal far_confirm : std_logic_vector(3 downto 0) := (others=>'0');
    signal far_prev : std_logic_vector(3 downto 0) := (others=>'0');
    signal known : std_logic_vector(3 downto 0);
    signal front_safe, front_clear, back_safe, turn_safe, left_clear, right_clear : boolean;
    signal goal_pattern_present, goal_candidate : boolean;
    signal goal_armed : std_logic := '0';
    signal goal_arm_count : natural range 0 to GOAL_ARM_SCANS := 0;
    signal goal_count : natural range 0 to GOAL_SCANS := 0;
    signal auto_restarts : natural range 0 to MAX_AUTO_RESTARTS := 0;
    signal stop_safe_scans : natural range 0 to 2 := 0;
    signal wall_right : std_logic := '1';
    signal wall_cm : natural range 0 to 511;
    signal wall_ok, wall_far : boolean;
    signal wall_seen : std_logic := '0';
    signal edge_count : natural range 0 to 2 := 0;
    signal state_scans, evasion_scans : natural range 0 to 63 := 0;
    signal settled_scans : natural range 0 to 2 := 0;
    signal wait_scans : natural range 0 to 6 := 0;
    signal retries : natural range 0 to MAX_RETRIES := 0;
    signal age : natural range 0 to WATCHDOG_CYCLES := WATCHDOG_CYCLES;
    signal armed, turn_finished : std_logic := '0';
    signal stall_count : natural range 0 to STALL_SCANS := 0;
    signal anchor_set, moving_entire_scan : std_logic := '0';
    signal motion_class : std_logic_vector(2 downto 0) := CMD_STOP;
    signal c : std_logic_vector(2 downto 0);
    signal vl,vr : natural range 0 to 255;
    signal start_int : std_logic;
    function moving_state(s:state_t) return boolean is
    begin return s=SEARCH_LIGHT or s=FOLLOW_LIGHT or s=TURN or s=FOLLOW_WALL or s=CLEAR_EDGE or s=REACQUIRE_LIGHT; end;
    function evasive(s:state_t) return boolean is
    begin return s=SELECT_DIRECTION or s=TURN or s=FOLLOW_WALL or s=CLEAR_EDGE or s=REACQUIRE_LIGHT; end;
begin
    d(0)<=to_integer(unsigned(distance_front)); d(1)<=to_integer(unsigned(distance_left));
    d(2)<=to_integer(unsigned(distance_right)); d(3)<=to_integer(unsigned(distance_back));
    GEN_VALID: for i in 0 to 3 generate
        valid(i)<='1' when dist_valid(i)='1' and d(i)>=2 and d(i)<=400 else '0';
    end generate;
    -- Distancia valida o dos pulsos largos completos consecutivos.
    -- 511 + no_echo=1 significa fuera de alcance segun hc_sr04_reader.
    -- 511 sin no_echo, o distancia 0: desconocido o demasiado cerca.
    GEN_KNOWN: for i in 0 to 3 generate
        known(i) <= '1' when valid(i)='1' or
            (ALLOW_CONFIRMED_FAR and d(i)=511 and no_echo(i)='1' and far_confirm(i)='1') else '0';
    end generate;
    front_safe <= known(0)='1' and d(0)>D_STOP and
        known(1)='1' and d(1)>=D_SIDE_MIN and known(2)='1' and d(2)>=D_SIDE_MIN;
    front_clear <= front_safe and d(0)>=D_CLEAR;
    back_safe <= known(3)='1' and d(3)>D_BACK_STOP and
        known(1)='1' and d(1)>=D_SIDE_MIN and known(2)='1' and d(2)>=D_SIDE_MIN;
    -- Giro sobre el centro: se comprueba el contorno completo.
    turn_safe <= known="1111" and d(0)>=D_SIDE_MIN and d(1)>=D_SIDE_MIN and
        d(2)>=D_SIDE_MIN and d(3)>=D_SIDE_MIN;
    left_clear <= known(1)='1' and d(1)>=D_CLEAR;
    right_clear <= known(2)='1' and d(2)>=D_CLEAR;
    goal_pattern_present <= (light_detected and GOAL_MASK)=GOAL_PATTERN;
    -- No confirmar meta al encender o al buscar. Primero debe haber una
    -- aproximacion frontal sin el patron, luego un cambio de patron estable.
    goal_candidate <= ENABLE_GOAL and goal_armed='1' and goal_pattern_present;
    wall_cm <= d(2) when wall_right='1' else d(1);
    wall_ok <= valid(2)='1' when wall_right='1' else valid(1)='1';
    wall_far <= (wall_ok and wall_cm>=D_WALL_END) or
        (wall_right='1' and known(2)='1' and d(2)=511) or
        (wall_right='0' and known(1)='1' and d(1)=511);
    command<=c; speed_left<=std_logic_vector(to_unsigned(vl,8)); speed_right<=std_logic_vector(to_unsigned(vr,8));
    state_out<=std_logic_vector(to_unsigned(state_t'pos(state),4));
    timer_duration_ms <= std_logic_vector(to_unsigned(TURN_MS,16)) when state=TURN else
        std_logic_vector(to_unsigned(REVERSE_MS,16)) when state=RECOVERY else
        std_logic_vector(to_unsigned(EDGE_MS,16)) when state=CLEAR_EDGE else (others=>'0');
    start_int<='1' when (state=TURN or state=RECOVERY or state=CLEAR_EDGE) and
        turn_finished='0' and armed='0' and timer_busy='0' and motor_ready='1' and
        c/=CMD_STOP and ns=state and reset='0' else '0';
    timer_start<=start_int;
    timer_cancel<='1' when ns/=state or reset='1' else '0';
    process(all)
        variable nxt:state_t;
        variable cmd:std_logic_vector(2 downto 0);
        variable l,r:natural range 0 to 255;
    begin
        nxt:=state; cmd:=CMD_STOP; l:=0; r:=0;
        case state is
            when INIT =>
                if age<WATCHDOG_CYCLES then nxt:=SEARCH_LIGHT; end if;
            when SEARCH_LIGHT | REACQUIRE_LIGHT =>
                if light_detected(0)='1' then
                    if front_clear then nxt:=FOLLOW_LIGHT;
                    elsif (valid(0)='1' and d(0)<=D_STOP) or wait_scans>=2 then nxt:=SELECT_DIRECTION;
                    end if;
                elsif state_scans>=MAX_EVASION_SCANS then nxt:=RECOVERY;
                elsif turn_safe then
                    -- El LDR posterior cambia la estrategia: elegir el giro
                    -- hacia el lado con mayor espacio cuando la luz esta atras.
                    if light_detected(1)='1' and light_detected(2)='0' then cmd:=CMD_LEFT;
                    elsif light_detected(2)='1' and light_detected(1)='0' then cmd:=CMD_RIGHT;
                    elsif light_detected(3)='1' and d(1)>d(2) then cmd:=CMD_LEFT;
                    else cmd:=CMD_RIGHT; end if;
                    l:=V_SEARCH; r:=V_SEARCH;
                elsif wait_scans>=2 then nxt:=SELECT_DIRECTION; end if;
            when FOLLOW_LIGHT =>
                if not front_safe then
                    if valid(0)='1' and d(0)<=D_STOP then nxt:=SELECT_DIRECTION;
                    elsif wait_scans>=2 then nxt:=SELECT_DIRECTION; end if;
                elsif light_detected(0)/='1' then nxt:=SEARCH_LIGHT;
                elsif goal_candidate and goal_count>=2 then nxt:=CHECK_GOAL;
                else
                    -- Frente prioritario: avanzar aunque tambien haya luz lateral.
                    cmd:=CMD_FORWARD; l:=V_FORWARD; r:=V_FORWARD;
                    if light_detected(1)='1' and light_detected(2)='0' and left_clear then l:=V_EVADE;
                    elsif light_detected(2)='1' and light_detected(1)='0' and right_clear then r:=V_EVADE; end if;
                end if;
            when CHECK_GOAL =>
                -- No depende de un objeto a cierta distancia. Motores frenados
                -- durante toda la confirmacion del patron de luz calibrado.
                if not front_safe then nxt:=SELECT_DIRECTION;
                elsif not goal_candidate then nxt:=SEARCH_LIGHT;
                elsif state_scans>=GOAL_SCANS then nxt:=GOAL; end if;
            when SELECT_DIRECTION =>
                if state_scans>=2 then
                    if front_clear and light_detected(0)='1' then nxt:=FOLLOW_LIGHT;
                    elsif turn_safe and (left_clear or right_clear) then nxt:=TURN;
                    else nxt:=RECOVERY; end if;
                end if;
            when TURN =>
                if turn_finished='1' then
                    if settled_scans>=2 then
                        if front_clear then
                            if light_detected(0)='1' then nxt:=FOLLOW_LIGHT;
                            else nxt:=FOLLOW_WALL; end if;
                        elsif turn_safe and (left_clear or right_clear) then nxt:=SELECT_DIRECTION;
                        else nxt:=RECOVERY; end if;
                    end if;
                elsif timer_done='1' then null;
                elsif not turn_safe then nxt:=RECOVERY;
                else
                    if wall_right='1' then cmd:=CMD_LEFT; else cmd:=CMD_RIGHT; end if;
                    l:=V_EVADE; r:=V_EVADE;
                end if;
            when FOLLOW_WALL =>
                if not front_safe then
                    if valid(0)='1' and d(0)<=D_STOP and turn_safe then nxt:=TURN;
                    elsif wait_scans>=2 then nxt:=RECOVERY; end if;
                elsif not wall_ok and not wall_far then
                    if wait_scans>=2 then nxt:=RECOVERY; end if;
                elsif edge_count>=2 and (wall_seen='1' or state_scans>=4) then nxt:=CLEAR_EDGE;
                else
                    cmd:=CMD_FORWARD; l:=V_EVADE; r:=V_EVADE;
                    if wall_ok and wall_cm<D_WALL_LOW then
                        if wall_right='1' and valid(1)='1' and d(1)>=D_SIDE_MIN+2 then l:=V_SLOW; r:=V_FAST;
                        elsif wall_right='0' and valid(2)='1' and d(2)>=D_SIDE_MIN+2 then l:=V_FAST; r:=V_SLOW; end if;
                    elsif wall_ok and wall_cm>D_WALL_HIGH and wall_cm<D_WALL_END then
                        if wall_right='1' then l:=V_FAST; r:=V_SLOW;
                        else l:=V_SLOW; r:=V_FAST; end if;
                    end if;
                end if;
            when CLEAR_EDGE =>
                if timer_done='1' then nxt:=REACQUIRE_LIGHT;
                elsif not front_safe then nxt:=SELECT_DIRECTION;
                else cmd:=CMD_FORWARD; l:=V_EVADE; r:=V_EVADE; end if;
            when RECOVERY =>
                if timer_done='1' then nxt:=SELECT_DIRECTION;
                elsif back_safe then cmd:=CMD_BACKWARD; l:=V_EVADE; r:=V_EVADE;
                elsif armed='1' or state_scans>=2 then
                    if turn_safe and (left_clear or right_clear) then nxt:=SELECT_DIRECTION;
                    else nxt:=STOP; end if;
                end if;
            when GOAL => null; -- meta confirmada: requiere reinicio del usuario.
            when STOP =>
                -- No queda enclavado por una falta de eco transitoria.
                -- Pausa y dos barridos seguros; si el fallo persiste no se mueve.
                if age<WATCHDOG_CYCLES and state_scans>=STOP_WAIT_SCANS and
                    stop_safe_scans>=2 and auto_restarts<MAX_AUTO_RESTARTS then
                    if front_clear and light_detected(0)='1' then nxt:=FOLLOW_LIGHT;
                    elsif turn_safe and (left_clear or right_clear) then nxt:=SEARCH_LIGHT;
                    elsif back_safe then nxt:=RECOVERY;
                    end if;
                end if;
        end case;
        if evasive(state) and evasion_scans>=MAX_EVASION_SCANS then nxt:=RECOVERY; end if;
        if moving_state(state) and stall_count>=STALL_SCANS then nxt:=RECOVERY; end if;
        if nxt=RECOVERY and state/=RECOVERY and state/=STOP and retries>=MAX_RETRIES then nxt:=STOP; end if;
        -- No usar la velocidad maxima al depender de una distancia fuera de rango.
        if cmd/=CMD_STOP and (valid/="1111" or
            (cmd=CMD_FORWARD and valid(0)='1' and d(0)<=D_SLOW)) then
            -- Reducir solo cuando se supera el limite y conservar diferencia.
            if l>V_FAR or r>V_FAR then
                if l>r then
                    if r>=l-V_FAR+V_SLOW then r:=r-(l-V_FAR);
                    else r:=V_SLOW; end if;
                    l:=V_FAR;
                elsif r>l then
                    if l>=r-V_FAR+V_SLOW then l:=l-(r-V_FAR);
                    else l:=V_SLOW; end if;
                    r:=V_FAR;
                else l:=V_FAR; r:=V_FAR; end if;
            end if;
        end if;
        if state/=INIT and state/=GOAL and state/=STOP and age=WATCHDOG_CYCLES then nxt:=STOP; end if;
        if reset='1' then nxt:=INIT; end if;
        if nxt/=state or reset='1' then cmd:=CMD_STOP; l:=0; r:=0; end if;
        ns<=nxt; c<=cmd; vl<=l; vr<=r;
    end process;
    process(clk)
        variable comparable:natural range 0 to 4;
        variable changed:boolean;
    begin
        if rising_edge(clk) then
            if reset='1' then
                state<=INIT; age<=WATCHDOG_CYCLES; state_scans<=0; evasion_scans<=0;
                settled_scans<=0; wait_scans<=0; retries<=0; wall_right<='1';
                wall_seen<='0'; edge_count<=0; armed<='0'; turn_finished<='0';
                anchor<=(others=>511); anchor_valid<=(others=>'0'); anchor_set<='0';
                stall_count<=0; moving_entire_scan<='0'; motion_class<=CMD_STOP;
                far_prev<=(others=>'0'); far_confirm<=(others=>'0');
                auto_restarts<=0; stop_safe_scans<=0;
                goal_armed<='0'; goal_arm_count<=0; goal_count<=0;
            else
                state<=ns;
                if scan_done='1' then age<=0;
                elsif age<WATCHDOG_CYCLES then age<=age+1; end if;
                -- Solo dos pulsos largos completos en barridos consecutivos.
                -- Un nuevo fallo o lectura valida elimina inmediatamente el permiso.
                for i in 0 to 3 loop
                    if no_echo(i)/='1' then far_confirm(i)<='0'; end if;
                    if scan_done='1' then
                        far_prev(i)<=no_echo(i);
                        far_confirm(i)<=no_echo(i) and far_prev(i);
                    end if;
                end loop;
                if ns/=state then state_scans<=0; wait_scans<=0;
                elsif scan_done='1' then
                    if state_scans<63 then state_scans<=state_scans+1; end if;
                    if c=CMD_STOP then
                        if wait_scans<6 then wait_scans<=wait_scans+1; end if;
                    else wait_scans<=0; end if;
                end if;
                if not evasive(state) then evasion_scans<=0;
                elsif scan_done='1' and evasion_scans<63 then evasion_scans<=evasion_scans+1; end if;
                if state=SELECT_DIRECTION and ns=TURN then
                    if left_clear and (not right_clear or d(1)>=d(2)) then wall_right<='1';
                    else wall_right<='0'; end if;
                end if;
                if ns/=state then armed<='0'; turn_finished<='0';
                else
                    if start_int='1' then armed<='1'; end if;
                    if state=TURN and timer_done='1' then turn_finished<='1'; end if;
                end if;
                -- Esperar dos fin de barrido estando detenido: el segundo
                -- contiene mediciones iniciadas despues de detenerse.
                if ns/=state or (state=TURN and timer_done='1') then settled_scans<=0;
                elsif ((state=SEARCH_LIGHT or state=REACQUIRE_LIGHT) and light_detected(0)='1') or
                    (state=TURN and turn_finished='1') then
                    if scan_done='1' and settled_scans<2 then settled_scans<=settled_scans+1; end if;
                else settled_scans<=0; end if;
                if state/=FOLLOW_WALL or ns/=state then wall_seen<='0'; edge_count<=0;
                elsif scan_done='1' then
                    if wall_ok and wall_cm<D_WALL_END then wall_seen<='1'; edge_count<=0;
                    elsif wall_far and front_safe then
                        if edge_count<2 then edge_count<=edge_count+1; end if;
                    else edge_count<=0; end if;
                end if;
                if state=STOP and ns/=STOP then
                    auto_restarts<=auto_restarts+1; retries<=0;
                    if ns=RECOVERY then retries<=1; end if;
                elsif ns=RECOVERY and state/=RECOVERY and retries<MAX_RETRIES then
                    retries<=retries+1;
                end if;
                if state/=STOP or ns/=STOP or age=WATCHDOG_CYCLES then stop_safe_scans<=0;
                elsif scan_done='1' then
                    if (front_clear and light_detected(0)='1') or
                        (turn_safe and (left_clear or right_clear)) or back_safe then
                        if stop_safe_scans<2 then stop_safe_scans<=stop_safe_scans+1; end if;
                    else stop_safe_scans<=0; end if;
                end if;
                -- Armar meta solo tras tres barridos con avance frontal sin el patron.
                -- Desarmar durante evasion o recuperacion; no confundir una pared iluminada.
                if not (state=FOLLOW_LIGHT or state=CHECK_GOAL or state=GOAL) or
                    (ns/=FOLLOW_LIGHT and ns/=CHECK_GOAL and ns/=GOAL) then
                    goal_armed<='0'; goal_arm_count<=0; goal_count<=0;
                elsif state=FOLLOW_LIGHT then
                    if not goal_pattern_present then goal_count<=0; end if;
                    if c/=CMD_FORWARD or motor_ready/='1' then goal_arm_count<=0; goal_count<=0;
                    elsif scan_done='1' then
                        if not goal_pattern_present then
                            if goal_arm_count<GOAL_ARM_SCANS then goal_arm_count<=goal_arm_count+1; end if;
                            if goal_arm_count>=GOAL_ARM_SCANS-1 then goal_armed<='1'; end if;
                        elsif goal_armed='1' then
                            if goal_count<GOAL_SCANS then goal_count<=goal_count+1; end if;
                        else goal_arm_count<=0; end if;
                    end if;
                end if;
                -- Atasco indirecto: comparar varias distancias respecto al
                -- ancla durante un movimiento sostenido. Sin encoders no es
                -- una prueba absoluta de inmovilidad. 20 barridos ~4.8 s.
                -- Solo avance sostenido (no giros, ni esperas, ni reversa).
                if c/=CMD_FORWARD or motor_ready/='1' or not (state=FOLLOW_LIGHT or state=FOLLOW_WALL) or ns/=state then
                    moving_entire_scan<='0'; anchor_set<='0'; stall_count<=0;
                elsif c/=motion_class then
                    moving_entire_scan<='0'; anchor_set<='0'; stall_count<=0;
                end if;
                if scan_done='1' then
                    motion_class<=c;
                    if c=CMD_FORWARD and motor_ready='1' and (state=FOLLOW_LIGHT or state=FOLLOW_WALL) and ns=state then
                        if moving_entire_scan='1' and c=motion_class then
                            comparable:=0; changed:=false;
                            for i in 0 to 3 loop
                                if valid(i)='1' and anchor_valid(i)='1' then
                                    comparable:=comparable+1;
                                    if abs(integer(d(i))-integer(anchor(i)))>=STALL_DELTA_CM then changed:=true; end if;
                                end if;
                            end loop;
                            if anchor_set='0' or comparable<2 or changed then
                                -- Reiniciar presupuesto de recuperacion al observar progreso
                                -- real estimado durante avance hacia la luz.
                                if state=FOLLOW_LIGHT and anchor_set='1' and comparable>=2 and changed then
                                    retries<=0; auto_restarts<=0;
                                end if;
                                anchor<=d; anchor_valid<=valid; anchor_set<='1'; stall_count<=0;
                            elsif stall_count<STALL_SCANS then stall_count<=stall_count+1; end if;
                        end if;
                        moving_entire_scan<='1';
                    else moving_entire_scan<='0'; end if;
                end if;
            end if;
        end if;
    end process;
end architecture;
