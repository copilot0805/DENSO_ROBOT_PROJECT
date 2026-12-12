'!TITLE "TASK12"
PROGRAM TASK12
    DEFINT l_str, pos, li1, crc_l
    DEFSTR ls1, l_s, r_s
    DEFDBL val1
    DO
        IF (I4 = I5) AND (I5 >= 90) THEN
            I5 = 0
            I4 = 0
        ENDIF
        IF (I1 = 1) AND (I5 < 100) THEN
            ls1 = S1

            'PRINTDBG "DEBUG S1 =", ls1

            IF (ls1 = "0,0,0,0,0,0") THEN
                J[I5] = (0,0,0,0,0,0)
                I5 = I5 + 1
                I1 = 0
            ELSE
                l_str = LEN(ls1)
                li1 = STRPOS(ls1, "#")
                IF( li1 = 0) THEN
                    'PRINTDBG "DEBUG: KHONG TIM THAY DAU #"
                    FLUSH #1
                    I1 = 0
                ELSE
                    l_s = LEFT$(ls1, li1 - 1)
                    r_s = RIGHT$(ls1, l_str - li1)
                    crc_l = VAL(r_s)
                    IF (crc_l <> LEN(l_s)) THEN
                        'PRINTDBG "DEBUG: SAI CRC. DO DAI TINH DUOC KHONG KHOP"
                        FLUSH #1
                        I1 = 0
                    ELSE
                        ls1 = l_s
                        l_str = LEN(ls1)
                        li1 = STRPOS(ls1, ",")
                        l_s = LEFT$(ls1, li1 - 1)
                        r_s = RIGHT$(ls1, l_str - li1)
                        pos = 1
                        val1 = VAL(l_s)*1.0 / 100
                        LETJ pos, J[I5] = val1
                        pos = pos + 1
                        DO WHILE li1 > 0
                            l_str = LEN(r_s)
                            li1 = STRPOS(r_s, ",")
                            IF (pos = 6) THEN
                                val1 = VAL(r_s)*1.0 / 100
                                LETJ pos, J[I5] = val1
                                pos = 1
                                I5 = I5 + 1
                                I1 = 0
                                EXIT DO
                            ENDIF
                            l_s = LEFT$(r_s, li1 - 1)
                            r_s = RIGHT$(r_s, l_str - li1)
                            val1 = VAL(l_s)*1.0 / 100
                            LETJ pos, J[I5] = val1
                            pos = pos + 1
                        LOOP
                        'PRINTDBG "DEBUG: PARSE THANH CONG, I5 MOI = ", I5
                    ENDIF
                ENDIF
            ENDIF
        ENDIF
        DELAY 5
    LOOP
END
