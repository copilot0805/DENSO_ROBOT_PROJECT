'!TITLE "TASK02"
PROGRAM TASK02
    DO
        COM_STATE #1, I10
        IF (I10 > 0) AND (I1 = 0) THEN
            LINEINPUT #1, S1
            I1 = 1
        ENDIF
        DELAY 10
    LOOP
END
