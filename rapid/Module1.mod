MODULE Module1
    ! Előre betanított alap-, oldal- és rajzolási kezdőpozíciók (wobj0 koordinátarendszerben)
    LOCAL CONST robtarget pHome:=[[598.033086018,-0.081,607.941447108],[0.010269683,0,0.999947265,0],[0,-1,0,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];
    LOCAL CONST robtarget pSideView:=[[1.611891571,602.030977877,607.941725518],[0.007271259,-0.706163904,0.707973917,0.007252669],[0,-1,0,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];
    LOCAL CONST robtarget pStart:=[[559.582,-60.715,33.5],[0,0,1,0],[-1,0,-1,0],[9E+09,9E+09,9E+09,9E+09,9E+09,9E+09]];

    ! Állapotkód a C# alkalmazástól (1: oldalállás, 2: alaphelyzet, 3: rajzolás)
    VAR num pos := -1;

    ! A megoldási útvonal töréspontjai (mm-ben, pStart-hoz viszonyítva)
    VAR num path_count;
    VAR num path_x{100};
    VAR num path_y{100};

    ! Be- és kilépési eltolás, valamint Z-tengelyes tollkezelési magasságok (mm)
    VAR num entry_exit_offs := 39;
    VAR num pen_up_z := 10;
    VAR num pen_down_z := -5;

    ! A pos változó alapján végrehajtja az oldalra kiforgatást, az alaphelyzetbe állást
    ! vagy a feltöltött tömbből a teljes labirintus-útvonal folyamatos megrajzolását.
    PROC main()
        VAR num last_x;
        VAR num last_y;
        VAR num exit_x;

        IF pos = 1 THEN
            ! Oldalállásba kiforgatás a kamera látómezejéből (ízületi mozgás)
            MoveJ pSideView, v100, fine, Filctoll_megfogo\WObj:=wobj0;

        ELSEIF pos = 2 THEN
            ! Visszatérés a biztonságos alaphelyzetbe (ízületi mozgás)
            MoveJ pHome, v100, fine, Filctoll_megfogo\WObj:=wobj0;

        ELSEIF pos = 3 THEN
            ! 1. Közelítés a START pont fölé felemelt tollal, majd lassú toll-leengedés
            MoveL Offs(pStart, 0, 0, pen_up_z), v100, fine, Filctoll_megfogo\WObj:=wobj0;
            MoveL Offs(pStart, 0, 0, pen_down_z), v50, fine, Filctoll_megfogo\WObj:=wobj0;

            ! 2. Belépés a START körből az első cella középpontjába
            MoveL Offs(pStart, entry_exit_offs, 0, pen_down_z), v50, z5, Filctoll_megfogo\WObj:=wobj0;

            last_x := entry_exit_offs;
            last_y := 0;

            ! 3. A feltöltött töréspontok folyamatos, megakadásmentes bejárása
            IF path_count > 0 THEN
                FOR i FROM 1 TO path_count DO
                    MoveL Offs(pStart, path_x{i}, path_y{i}, pen_down_z), v50, z5, Filctoll_megfogo\WObj:=wobj0;
                    last_x := path_x{i};
                    last_y := path_y{i};
                ENDFOR
            ENDIF

            ! 4. Kilépés a FINISH kör közepére (fine), majd a toll felemelése
            exit_x := last_x + entry_exit_offs;
            MoveL Offs(pStart, exit_x, last_y, pen_down_z), v50, fine, Filctoll_megfogo\WObj:=wobj0;
            MoveL Offs(pStart, exit_x, last_y, pen_up_z), v100, fine, Filctoll_megfogo\WObj:=wobj0;
        ENDIF
    ENDPROC
ENDMODULE
