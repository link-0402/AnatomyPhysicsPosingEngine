// The offline suite: every test prints one line starting "ok  " or "FAIL", the run ends with "all passed" or "N failed".
var failed = 0;

void Check(string name, bool ok, string detail = "") {
    Console.WriteLine($"{(ok ? "ok  " : "FAIL")} {name}{(detail.Length > 0 ? ": " + detail : "")}");
    if(!ok) failed++;
}

Check("the suite runs", true);

Console.WriteLine(failed == 0 ? "all passed" : $"{failed} failed");
return failed;
