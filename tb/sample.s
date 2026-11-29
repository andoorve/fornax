# Sample program for 4-core prog_tb: compute sum 1..10, halt
        li   x5, 0        # sum = 0
        li   x6, 10       # counter = 10
loop:   beqz x6, done
        add  x5, x5, x6
        addi x6, x6, -1
        j    loop
done:   coll.add x7, x5
        sw x7, 0x500(x0)
        halt              # dedicated halt (0x0000007B)
