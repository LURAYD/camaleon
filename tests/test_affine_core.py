"""Independent differential check of iscpe_affine.v. Requires Python 3.10+, iverilog and vvp."""
from pathlib import Path
import itertools
import random
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
SEED = 2701
BASE = [0] + [1 << i for i in range(8)]
PAIRS = [(1 << i) | (1 << j) for i, j in itertools.combinations(range(8), 2)]


def crc(x):
    c = 0xA5 ^ x
    for _ in range(8):
        c = ((c << 1) & 255) ^ (7 if c & 128 else 0)
    return c ^ 0x3C


def campaign():
    # Independent oracle: enumerate ALL XOR subsets of augmented training pairs.
    # No row reduction. At most 512 keys, including even subsets (bit 8 = 0).
    vectors = []
    def reset():
        nonlocal span, conflict
        span = {0: 0}
        conflict = False
        vectors.append((1, 0, 0, 0, 0, 0, 0, 0))
    span, conflict = {}, False

    def step(x, y=None):
        nonlocal conflict
        train = y is not None
        key = x | 256
        if train and not conflict:
            if key in span:
                conflict = span[key] != y
            else:
                span.update({k ^ key: v ^ y for k, v in span.items()})
        allow = not train and not conflict and key in span
        reply = span[key] if allow else 0
        vectors.append((0, int(train), x, y or 0, len(span).bit_length()-1,
                        int(conflict), int(allow), reply))
        return reply if allow else None

    reset()
    counts = []
    for i in range(10):
        if i:
            x = BASE[i-1]
            step(x, crc(x))
        answers = [step(k) for k in range(256)]
        counts.append(sum(y is not None for y in answers))
        assert all(y is None or y == crc(k) for k, y in enumerate(answers))
    assert counts == [0,1,2,4,8,16,32,64,128,256]
    print("CRC8: coverage per rank 0..9:", counts)
    print("Full rank: 247/247 unseen, 9/9 training values")
    rng = random.Random(SEED)
    for _ in range(32):
        reset()
        weights = [rng.randrange(256) for _ in range(9)]
        def target(x):
            out = weights[0]
            for j in range(8):
                if (x >> j) & 1:
                    out ^= weights[j+1]
            return out
        for x in rng.sample(range(256), 18) + rng.sample(BASE, 9):
            step(x, target(x))
            for k in rng.sample(range(256), 5):
                v = step(k)
                assert v is None or v == target(k)
        assert all(step(x) == target(x) for x in range(256))
        k = rng.randrange(256)
        step(k, target(k) ^ 1)
        assert conflict and step(k) is None
        step(k, target(k))
        assert step(k) is None
    print("32 random affine maps, seed", SEED, "including dependent rows and conflicts")

    # Outside the model: deliberately hide a quadratic or cubic term.
    for mask, expected in [(3,64),(7,32)]:
        def black_box(x):
            return crc(x) ^ int((x & mask) == mask)
        reset()
        for x in BASE:
            step(x, black_box(x))
        errors = sum(step(x) != black_box(x) for x in range(256))
        assert errors == expected
        for x in PAIRS:
            step(x, black_box(x))
        assert conflict == (mask == 3)
        assert (step(mask) is None) == conflict
        print(f"Out of model, degree {mask.bit_count()}: {errors}/256 wrong before "
              f"validation, conflict after 28 pair checks = {conflict}")
    return vectors


BENCH = r"""
`timescale 1ns/1ps
module differential;
reg clk=0, rst_n=0, start=0, train=0;
reg [7:0] x=0,y=0;
wire busy,done,allow,conflict;
wire [7:0] reply;
wire [3:0] rank;
integer fd,line,rc,t,res,tr,xx,yy,rr,cc,aa,ans;
affine_reply dut(clk,rst_n,start,train,x,y,busy,done,allow,reply,conflict,rank);
always #10 clk=~clk;
task fail;
begin
  $display("FAIL vector=%d cycle=%d rank=%d conflict=%b allow=%b reply=%h",line,t,rank,conflict,allow,reply);
  $finish;
end endtask
initial begin
  fd=$fopen("vectors.txt","r"); line=0;
  if(!fd) fail;
  while (!$feof(fd)) begin
    rc=$fscanf(fd,"%d %d %d %d %d %d %d %d\n",res,tr,xx,yy,rr,cc,aa,ans);
    if (rc!=8) fail;
    line=line+1;
    @(negedge clk); rst_n=!res; start=!res; train=tr; x=xx; y=yy;
    @(posedge clk); #1;
    if(done!==0 || allow!==0 || busy!==!res) fail;
    if(res) begin
      if(rank!==0 || conflict!==0) fail;
    end else begin
      for(t=1;t<=9;t=t+1) begin
        @(negedge clk); start=(t==4); train=!tr; x=~xx; y=~yy;
        @(posedge clk); #1;
        if (t<9 && (done!==0 || allow!==0 || busy!==1)) fail;
      end
      if (done!==1 || busy!==0 || rank!==rr[3:0] || conflict!==cc[0] ||
          allow!==aa[0] || reply!==ans[7:0]) fail;
    end
  end
  $display("PASS vectors=%0d",line); $finish;
end
endmodule
"""


if __name__ == "__main__":
    vectors = campaign()
    with tempfile.TemporaryDirectory(prefix="camaleon_test_") as tmp:
        run = Path(tmp)
        (run/"vectors.txt").write_text("".join(" ".join(map(str, v))+"\n" for v in vectors), encoding="ascii")
        (run/"diff.v").write_text(BENCH, encoding="ascii")
        subprocess.run(["iverilog","-g2005","-s","differential","-o","sim.vvp",
                        str(HERE.parent/"src"/"iscpe_affine.v"),"diff.v"], cwd=run, check=True)
        output = subprocess.check_output(["vvp","sim.vvp"], cwd=run, text=True)
        print(output.strip())
        if f"PASS vectors={len(vectors)}" not in output or "FAIL" in output:
            raise SystemExit("RTL mismatch")
