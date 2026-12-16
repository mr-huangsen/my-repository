#include "common/qp_solve.h"
#include <memory>

QpSolve::QpSolve(){}
QpSolve::~QpSolve(){}

bool QpSolve::run(Eigen::MatrixXd P,Eigen::VectorXd q,Eigen::MatrixXd A,Eigen::VectorXd l_inf,Eigen::VectorXd u_sup)
{

    osqp_solution.resize(0);
    failure_reason.clear();
    const c_int n = P.rows(), m = A.rows();
    if (n == 0 || P.cols() != n || q.size() != n || A.cols() != n ||
        l_inf.size() != m || u_sup.size() != m) {
        failure_reason = fmt::format("invalid QP dimensions vars={} rows={}", n, m);
        return false;
    }
    if (!P.allFinite() || !A.allFinite() || !q.allFinite()) {
        failure_reason = "non-finite QP matrix or cost";
        return false;
    }
    for (c_int i = 0; i < m; ++i) {
        if (!(l_inf[i] <= u_sup[i])) {
            failure_reason = fmt::format("invalid QP bounds row={} lower={} upper={}", i, l_inf[i], u_sup[i]);
            return false;
        }
    }

    P.triangularView<Eigen::StrictlyLower>().setZero();
    std::vector<c_int> pi, pp, ai, ap;
    std::vector<c_float> px, ax;
    createCSC(P, pi, pp, px);
    createCSC(A, ai, ap, ax);
    // CSC 只借用上面各向量的内存，工作区在所有退出路径上先释放。
    csc hessian{static_cast<c_int>(px.size()), n, n, pp.data(), pi.data(), px.data(), -1};
    csc constraints{static_cast<c_int>(ax.size()), m, n, ap.data(), ai.data(), ax.data(), -1};
    OSQPData data{};
    data.n = n;
    data.m = m;
    data.P = &hessian;
    data.A = &constraints;
    data.q = q.data();
    data.l = l_inf.data();
    data.u = u_sup.data();

    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = false;
    settings.polish = true;
    settings.eps_abs = 1e-5;
    settings.eps_rel = 1e-5;
    OSQPWorkspace* raw = nullptr;
    const auto error = osqp_setup(&raw, &data, &settings);
    std::unique_ptr<OSQPWorkspace, decltype(&osqp_cleanup)> work(raw, osqp_cleanup);
    if (error || !work) {
        failure_reason = fmt::format("OSQP setup failed code={}", error);
        return false;
    }
    const auto solve_error = osqp_solve(work.get());
    if (solve_error || !work->info) {
        failure_reason = fmt::format("OSQP solve failed code={}", solve_error);
        return false;
    }
    const auto& info = *work->info;
    if ((info.status_val != OSQP_SOLVED && info.status_val != OSQP_SOLVED_INACCURATE) ||
        !work->solution || !work->solution->x) {
        failure_reason = fmt::format("OSQP status='{}' iter={}/{} pri_res={:.3e} dua_res={:.3e} vars={} rows={}",
                                     info.status, info.iter, settings.max_iter, info.pri_res, info.dua_res, n, m);
        return false;
    }
    osqp_solution = Eigen::Map<const Eigen::VectorXd>(work->solution->x, n);
    if (!osqp_solution.allFinite()) {
        failure_reason = "non-finite OSQP solution";
        return false;
    }
    return true;
}

void QpSolve::createCSC(const Eigen::MatrixXd& P, std::vector<c_int>& rowind, std::vector<c_int>& colptr, std::vector<c_float>& values) {
    int rows = P.rows();
    int cols = P.cols();
    
    // 行索引、列指针和数值数组
    rowind.clear();
    colptr.clear();
    values.clear();
    
    // 初始化列指针
    colptr.push_back(0);  // 第一个列指针为0
    
    // 遍历矩阵的每一列，查找非零元素
    for (int j = 0; j < cols; ++j) {
        for (int i = 0; i < rows; ++i) {
            if (P(i, j) != 0.0) {
                rowind.push_back(i);      // 保存行索引
                values.push_back(P(i, j)); // 保存值
            }
        }
        colptr.push_back(rowind.size()); // 每一列的结束位置
    }
}
void QpSolve::print_csc_matrix(csc* matrix) {
    // 获取矩阵的维度和数据
    int m = matrix->m;  // 行数
    int n = matrix->n;  // 列数
    int nzmax = matrix->nzmax;  // 非零元素数量
    c_int* p = matrix->p;  // 列指针
    c_int* i = matrix->i;  // 行索引
    double* x = matrix->x;  // 非零元素值

    
    // 打印矩阵的维度
    std::cout << "Matrix dimensions: " << m << " x " << n << std::endl;
    std::cout << "Number of non-zero elements: " << nzmax << std::endl;

    //打印每个非零元素的位置和值
    for (int col = 0; col < n; ++col) {
        std::cout << "Column " << col << ": ";
        for (int idx = p[col]; idx < p[col + 1]; ++idx) {
            std::cout << "Row " << i[idx] << " = " << x[idx] << "; ";
        }
        std::cout << std::endl;
    }
}