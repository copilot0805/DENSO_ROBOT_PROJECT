'!TITLE "TASK32"
PROGRAM TASK32
    MOTOR ON
    TAKEARM
    SPEED 51
    WHILE 1
        IF I4 < I5 THEN
            DRIVEA @P (1, JOINT(1, J[I4])), (2, JOINT(2, J[I4])), (3, JOINT(3, J[I4])), (4, JOINT(4, J[I4])), (5, JOINT(5, J[I4])), (6, JOINT(6, J[I4])), NEXT
            I4 = I4 + 1
        ENDIF
        DELAY 10
    WEND
END
