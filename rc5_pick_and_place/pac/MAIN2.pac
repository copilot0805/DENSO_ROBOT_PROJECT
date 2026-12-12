'!TITLE "MAIN2"
PROGRAM MAIN2
    DEFINT li1
    I1 = 0
    I4 = 0
    I5 = 0
    FLUSH #1
    FOR li1 = 0 TO 99
        J[li1] = (0,0,0,0,0,0)
    NEXT li1
    RUN TASK02, C = 10
    DELAY 20
    RUN TASK12, C = 15
    RUN TASK32, C = 35
    RUN GET_J2, C = 100
END
