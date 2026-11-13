/* 主机侧验证: dir_jud() 最短路径决策
 *
 * 物理事实(现场确认): DIR=0(正转/顺时针) 经过工位 1→2→3→4→5→1,
 *                     DIR=1(反转/逆时针) 经过工位 5→4→3→2→1。
 *
 * 本测试直接从 Core/Src/step_motor.c 里解析 station_order_fwd[] 表,
 * 再复刻 dir_jud() 的算法, 对全部 5×5 组(当前位置, 目标位置)比对最短路径。
 *
 * 编译运行: cd doc && gcc -std=c99 -o dir_jud_test dir_jud_test.c && ./dir_jud_test
 */
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#define SRC_PATH "../Core/Src/step_motor.c"
#define N 5

static int DIR;
static int station_order[N];

/* 被测函数: 与 Core/Src/step_motor.c 的 dir_jud() 逐行一致 */
static int dir_jud(int target_num, int current_num)
{
    int cur_idx = -1, tgt_idx = -1;
    int i;

    for (i = 0; i < N; i++) {
        if (station_order[i] == current_num) cur_idx = i;
        if (station_order[i] == target_num)  tgt_idx = i;
    }

    if (cur_idx < 0 || tgt_idx < 0) {
        int fwd = (target_num - current_num + N) % N;
        DIR = (fwd <= 2) ? 0 : 1;
        return DIR;
    }

    int fwd = (tgt_idx - cur_idx + N) % N;
    DIR = (fwd <= 2) ? 0 : 1;
    return DIR;
}

/* 从 step_motor.c 解析出 station_order_fwd[] 的真实取值 */
static int load_table(const char *path, int out[N])
{
    FILE *fp = fopen(path, "r");
    char line[512];
    if (!fp) { printf("打不开 %s\n", path); return -1; }

    while (fgets(line, sizeof(line), fp)) {
        char *p = strstr(line, "station_order_fwd[5]");
        if (!p) continue;
        p = strchr(p, '{');
        if (!p) continue;
        p++;
        for (int i = 0; i < N; i++) {
            while (*p == ' ' || *p == '\t') p++;
            out[i] = (int)strtol(p, &p, 10);
            while (*p == ' ' || *p == '\t') p++;
            if (*p == ',') p++;
        }
        fclose(fp);
        return 0;
    }
    fclose(fp);
    printf("在 %s 中找不到 station_order_fwd[5] 定义\n", path);
    return -1;
}

int main(void)
{
    int fails = 0, checked = 0;

    if (load_table(SRC_PATH, station_order) != 0) return 2;

    printf("读取到的表: {");
    for (int i = 0; i < N; i++) printf("%d%s", station_order[i], i < N - 1 ? ", " : "");
    printf("}\n\n");

    /* 表必须是 1..5 的一个排列, 否则工位号查找会失配 */
    for (int v = 1; v <= N; v++) {
        int hit = 0;
        for (int i = 0; i < N; i++) if (station_order[i] == v) hit++;
        if (hit != 1) { printf("FAIL: 表非法, 工位%d 出现%d次\n", v, hit); fails++; }
    }

    for (int cur = 1; cur <= N; cur++) {
        for (int tgt = 1; tgt <= N; tgt++) {
            if (cur == tgt) continue;
            checked++;

            int fwd_total = (tgt - cur + N) % N;      /* 正转步数 */
            int rev_total = (N - fwd_total) % N;      /* 反转步数 */
            int exp_dir   = (fwd_total <= rev_total) ? 0 : 1;
            int exp_steps = (exp_dir == 0) ? fwd_total : rev_total;

            int got_dir   = dir_jud(tgt, cur);
            int got_steps = (got_dir == 0) ? fwd_total : rev_total;

            if (got_dir != exp_dir || got_steps != exp_steps) {
                printf("FAIL %d->%d: dir=%d(%d步)  期望 dir=%d(%d步)\n",
                       cur, tgt, got_dir, got_steps, exp_dir, exp_steps);
                fails++;
            }
        }
    }

    printf("共检查 %d 组, 不符 %d 组\n", checked, fails);
    printf(fails ? "=> 最短路径决策有误\n" : "=> 全部走最短路径\n");
    return fails != 0;
}
